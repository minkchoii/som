# File: my_lidar_subscriber/lidar_trigger_drive.py
#!/usr/bin/env python3
import os, sys, time, math, subprocess
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# ===== GPIO 기본 세팅 (필요시 환경변수로 바꿀 수 있게) =====
GPIOSET_PATH = os.environ.get("GPIOSET_PATH", "/usr/bin/gpioset")
GPIO_CHIP    = os.environ.get("GPIO_CHIP", "gpiochip4")

# 수동조작 코드와 동일한 BCM 핀
MOTOR_A_FRONT = int(os.environ.get("MOTOR_A_FRONT", "17"))
MOTOR_A_BACK  = int(os.environ.get("MOTOR_A_BACK",  "27"))
MOTOR_B_FRONT = int(os.environ.get("MOTOR_B_FRONT", "24"))
MOTOR_B_BACK  = int(os.environ.get("MOTOR_B_BACK",  "23"))

def gpioset_lines(chip, a_f,a_b,b_f,b_b, verbose=False):
    cmd = [GPIOSET_PATH, chip,
           f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
           f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
    if verbose:
        print("[gpioset]", " ".join(map(str, cmd)))
    subprocess.run(cmd, check=True)

class Motor:
    def __init__(self, chip: str, verbose: bool, node: Node):
        self.chip = chip
        self.verbose = verbose
        self.node = node
        self.last_cmd = "stop"
        self.stop()

    def stop(self):
        try:
            gpioset_lines(self.chip, 0,0,0,0, self.verbose)
            self.last_cmd = "stop"
        except Exception as e:
            self.node.get_logger().error(f"[MOTOR] stop 실패: {e}")

    def forward_pulse(self, ms: int):
        try:
            gpioset_lines(self.chip, 1,0,1,0, self.verbose)
            self.last_cmd = "forward"
            time.sleep(ms/1000.0)
            gpioset_lines(self.chip, 0,0,0,0, self.verbose)
        except Exception as e:
            self.node.get_logger().error(f"[MOTOR] forward 실패: {e}")

class LidarTriggerDrive(Node):
    """
    라이다에서 유효 값이 '하나라도' 들어오면 전진 펄스를 줌.
    /scan이 끊기면 워치독으로 정지.
    """
    def __init__(self):
        super().__init__("lidar_trigger_drive")

        # 파라미터
        self.declare_parameter("gpio_chip", GPIO_CHIP)
        self.declare_parameter("verbose_gpio", False)

        self.declare_parameter("forward_pulse_ms", 120)  # 전진 펄스 길이
        self.declare_parameter("decision_period", 0.20)  # 주기(초) - 너무 짧으면 모터에 무리
        self.declare_parameter("watchdog_timeout", 0.8)  # 스캔 끊기면 정지
        self.declare_parameter("min_valid", 0.03)        # 유효 최소(노이즈 컷)
        self.declare_parameter("max_valid", 10.0)        # 유효 최대

        self.chip           = str(self.get_parameter("gpio_chip").value)
        self.verbose_gpio   = bool(self.get_parameter("verbose_gpio").value)
        self.forward_ms     = int(self.get_parameter("forward_pulse_ms").value)
        self.period         = float(self.get_parameter("decision_period").value)
        self.watchdog       = float(self.get_parameter("watchdog_timeout").value)
        self.min_valid      = float(self.get_parameter("min_valid").value)
        self.max_valid      = float(self.get_parameter("max_valid").value)

        self.motor = Motor(self.chip, self.verbose_gpio, self)

        self.last_scan_time = 0.0
        self.has_any_valid  = False

        self.sub = self.create_subscription(LaserScan, "/scan", self.cb_scan, 10)
        self.timer = self.create_timer(self.period, self.loop)

        self.get_logger().info(
            f"[START] chip={self.chip}, pulse={self.forward_ms}ms, period={self.period}s"
        )

    def cb_scan(self, msg: LaserScan):
        self.last_scan_time = time.time()
        # 유효 값이 하나라도 있는지 체크 (360도 전부 상관X)
        self.has_any_valid = any(
            (d is not None) and math.isfinite(d) and (self.min_valid < d < self.max_valid)
            for d in msg.ranges
        )

    def loop(self):
        now = time.time()

        # 워치독: 스캔 끊김
        if (now - self.last_scan_time) > self.watchdog:
            if self.motor.last_cmd != "stop":
                self.get_logger().warn("스캔 끊김 → 정지")
                self.motor.stop()
            return

        # 유효 값이 '하나라도' 들어오면 전진 펄스
        if self.has_any_valid:
            self.motor.forward_pulse(self.forward_ms)
        else:
            # 값이 전부 inf/0 등 비유효면 정지 유지
            if self.motor.last_cmd != "stop":
                self.get_logger().info("유효값 없음 → 정지")
                self.motor.stop()

def main():
    # gpioset 때문에 root 권한 필요 (또는 udev로 권한 열기)
    if os.geteuid() != 0:
        print("root 권한 필요. 예) sudo -E bash -c \"source /opt/ros/jazzy/setup.bash && "
              "source ~/ros2_ws/install/setup.bash && ros2 run my_lidar_subscriber lidar_trigger_drive\"",
              file=sys.stderr)
        sys.exit(1)

    rclpy.init()
    node = LidarTriggerDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("정지 및 종료")
        node.motor.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
