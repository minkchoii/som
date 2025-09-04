# File: ~/ros2_ws/src/my_lidar_subscriber/my_lidar_subscriber/lidar_reader.py
#
# Usage:
#   colcon build --symlink-install
#   . install/setup.bash
#   ros2 run my_lidar_subscriber my_lidar_subscriber
#
# Endpoints:
#   GET  /scan.json   -> latest LIDAR scan as JSON (CORS enabled)
#   GET  /status      -> JSON: { recording, frame_count, output_dir }
#   POST /start_record, /stop_record (optional toggles; no server-side image saving)
#
# Notes:
# - This version no longer renders server-side images. It just exposes scan data.
# - You can host the HTML UI anywhere; it fetches from http://<pi-ip>:<port>/scan.json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

import math
import threading
import io
import os
import time
import json
from datetime import datetime, timezone

import http.server
import socketserver

# ------------------------- Shared state -------------------------
latest_scan_bytes = None           # JSON-encoded bytes of the latest scan
scan_lock = threading.Lock()

recording_lock = threading.Lock()
recording = False
frame_counter = 0

# Kept for compatibility; not used for image saving now
output_dir = os.path.abspath(os.path.join(os.getcwd(), "recorded_frames"))
os.makedirs(output_dir, exist_ok=True)

# ------------------------- Visualization constants (for client hint only) -------------------------
MAX_RANGE_METERS = 20.0  # we'll clip ranges to this when exporting JSON

class LidarRecorderNode(Node):
    """
    Subscribes to /scan and publishes a JSON-serializable snapshot via /scan.json.
    No server-side image rendering.
    """
    def __init__(self):
        super().__init__("lidar_json_server_node")
        self.subscription = self.create_subscription(
            LaserScan, "/scan", self.scan_callback, 10
        )
        self.get_logger().info("LIDAR JSON Server started. Use /scan.json to fetch data.")

    def scan_callback(self, msg: LaserScan):
        global latest_scan_bytes, frame_counter

        # Build a compact JSON snapshot
        # Clip ranges to [0, MAX_RANGE_METERS] and drop NaNs/inf/negatives
        rngs = []
        finite = math.isfinite
        clip = lambda d: MAX_RANGE_METERS if d > MAX_RANGE_METERS else d

        for d in msg.ranges:
            if not finite(d) or d <= 0.0:
                rngs.append(None)   # preserve index alignment; client can skip None
            else:
                rngs.append(clip(float(d)))

        with recording_lock:
            rec_state = recording

        snapshot = {
            "ts_iso": datetime.now(timezone.utc).isoformat(),
            "angle_min": float(msg.angle_min),
            "angle_max": float(msg.angle_max),
            "angle_increment": float(msg.angle_increment),
            "range_min": float(msg.range_min),
            "range_max": float(min(msg.range_max, MAX_RANGE_METERS)),
            "ranges": rngs,                      # list[float | null]
            "intensities": list(msg.intensities) if msg.intensities else None,
            "recording": rec_state,
            "frame_index": frame_counter,
            "meta": {
                "max_range_m": MAX_RANGE_METERS,
                "note": "Ranges are clipped to max_range_m; nulls mean invalid/unseen."
            }
        }

        payload = json.dumps(snapshot, separators=(",", ":"), ensure_ascii=False).encode("utf-8")

        with scan_lock:
            latest_scan_bytes = payload

        if rec_state:
            with recording_lock:
                frame_counter += 1


# ------------------------- Web server -------------------------

class ThreadingTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True

class JsonHandler(http.server.SimpleHTTPRequestHandler):
    """
    GET  /scan.json  -> latest LIDAR snapshot as JSON
    GET  /status     -> server status
    POST /start_record, /stop_record
    """

    def _send_cors_headers(self):
        # Allow cross-origin requests so a page on another host can fetch from the Pi
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def do_OPTIONS(self):
        self.send_response(200)
        self._send_cors_headers()
        self.end_headers()

    def do_GET(self):
        if self.path == "/scan.json":
            with scan_lock:
                if latest_scan_bytes:
                    self.send_response(200)
                    self._send_cors_headers()
                    self.send_header("Content-Type", "application/json; charset=utf-8")
                    self.send_header("Content-Length", str(len(latest_scan_bytes)))
                    self.end_headers()
                    self.wfile.write(latest_scan_bytes)
                else:
                    self.send_response(204)  # No Content yet
                    self._send_cors_headers()
                    self.end_headers()
            return

        if self.path == "/status":
            with recording_lock:
                data = {
                    "recording": recording,
                    "frame_count": frame_counter,
                    "output_dir": output_dir,
                }
            payload = json.dumps(data).encode("utf-8")
            self.send_response(200)
            self._send_cors_headers()
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)
            return

        # Optional: a tiny landing page
        if self.path == "/":
            msg = b"LIDAR JSON Server. Use /scan.json to fetch the latest scan."
            self.send_response(200)
            self._send_cors_headers()
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(msg)))
            self.end_headers()
            self.wfile.write(msg)
            return

        super().do_GET()

    def do_POST(self):
        global recording
        if self.path == "/start_record":
            with recording_lock:
                recording = True
            self._send_json({"ok": True, "recording": True})
            return

        if self.path == "/stop_record":
            with recording_lock:
                recording = False
            self._send_json({"ok": True, "recording": False})
            return

        self.send_error(404, "Unknown endpoint")

    def _send_json(self, obj, code=200):
        payload = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self._send_cors_headers()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)


# ------------------------- Main -------------------------

def main(args=None):
    PORT = 8000  # change if you prefer

    rclpy.init(args=args)
    node = LidarRecorderNode()

    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    with ThreadingTCPServer(("", PORT), JsonHandler) as httpd:
        print(f"JSON server at http://0.0.0.0:{PORT}  (use /scan.json)")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            print("Shutting down…")
            httpd.shutdown()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()

