# File: my_lidar_subscriber/avoid_drive.py
#!/usr/bin/env python3
import os, sys, math, time, subprocess
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import LaserScan

# ===== GPIO / gpioset =====
GPIOSET_PATH = '/usr/bin/gpioset'
CHIP = 'gpiochip4'   # 환경에 맞게 0/4 등 확인

# BCM 핀 (모터 드라이버 IN)
MOTOR_A_FRONT = 17
MOTOR_A_BACK  = 27
MOTOR_B_FRONT = 24
MOTOR_B_BACK  = 23

class GpioHold:
    """ gpioset -m signal로 라인 유지, 상태 변경 시 이전 프로세스 종료 """
    def __init__(self, node: Node):
        self.node = node
        self.proc: Optional[subprocess.Popen] = None
        self.state = (0,0,0,0)

    def _spawn(self, a_f:int,a_b:int,b_f:int,b_b:int):
        cmd = [GPIOSET_PATH, "-m", "signal", CHIP,
               f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
               f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.state = (a_f,a_b,b_f,b_b)

    def _kill(self):
        if self.proc is not None:
            try:
                self.proc.terminate()
                try: self.proc.wait(timeout=0.2)
                except subprocess.TimeoutExpired: self.proc.kill()
            except Exception as e:
                self.node.get_logger().warn(f"gpioset 종료 경고: {e}")
            finally:
                self.proc = None

    def set(self, a_f:int,a_b:int,b_f:int,b_b:int):
        if self.proc is not None and self.state == (a_f,a_b,b_f,b_b):
            return
        self._kill()
        if (a_f|a_b|b_f|b_b) == 0:
            self.state = (0,0,0,0)
            return
        try:
            self._spawn(a_f,a_b,b_f,b_b)
        except Exception as e:
            self.node.get_logger().error(f"gpioset -m signal 실패: {e}")

    def force_low_pulse(self, usec:int=1000):
        try:
            subprocess.run([GPIOSET_PATH, "-m", "time", "-u", str(usec), CHIP,
                            f"{MOTOR_A_FRONT}=0", f"{MOTOR_A_BACK}=0",
                            f"{MOTOR_B_FRONT}=0", f"{MOTOR_B_BACK}=0"],
                           check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass

    def cleanup(self):
        self._kill()
        self.force_low_pulse(1000)

class Motor:
    """모터 상태 유지 + 상태 변경 로그"""
    def __init__(self, node: Node):
        self.node = node
        self.hold = GpioHold(node)
        self.last_cmd = "stop"
        self.set_stop()

    def set_forward(self):
        if self.last_cmd != "forward":
            self.node.get_logger().info("모터: 직진중")
        self.hold.set(1,0,1,0); self.last_cmd = "forward"

    def set_left(self):
        if self.last_cmd != "left":
            self.node.get_logger().info("모터: 좌회전중")
        self.hold.set(0,1,1,0); self.last_cmd = "left"

    def set_right(self):
        if self.last_cmd != "right":
            self.node.get_logger().info("모터: 우회전중")
        self.hold.set(1,0,0,1); self.last_cmd = "right"

    def set_stop(self):
        import time
        self.set_backward()
        time.sleep(0.5)
        if self.last_cmd != "stop":
            self.node.get_logger().info("모터: 정지")
        self.hold.set(0,0,0,0); self.last_cmd = "stop"
        self.hold.force_low_pulse(800)

    def set_backward(self):
        if self.last_cmd != "backward":
            self.node.get_logger().info("모터: 후진중")
        self.hold.set(0,1,0,1); self.last_cmd = "backward"

    def cleanup(self):
        self.hold.cleanup()

# ===== 라이다 회피 노드 =====
class AvoidNode(Node):
    """
    /scan(SENSOR_DATA QoS) → 전방부채꼴 평가 → 라이다 값만으로 전진/회전/정지.
    - 유효 스캔 없거나 끊기면 항상 STOP.
    - dmin < stop_distance  : 더 열린 쪽 회전(유지)
    - dmin ≥ caution_distance: 전진(유지)
    - 그 사이               : 미세 회전(유지)
    - 상태 로그는 정지 포함 항상 status_period마다 출력.
    """
    def __init__(self):
        super().__init__("front_arc_avoid")

        # 파라미터
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("front_fov_deg", 60.0)
        self.declare_parameter("angle_offset_deg", 0.0)
        self.declare_parameter("stop_distance", 0.01)
        self.declare_parameter("caution_distance", 0.1)
        self.declare_parameter("decision_period", 0.10)
        self.declare_parameter("min_valid", 0.01)
        self.declare_parameter("max_valid", 1.0)
        self.declare_parameter("watchdog_timeout", 1.0)
        self.declare_parameter("left_bias", 1.00)
        self.declare_parameter("right_bias", 1.00)
        self.declare_parameter("status_period", 0.20)
        self.declare_parameter("startup_selftest", True)
        self.declare_parameter("selftest_ms", 150)

        gp = self.get_parameter
        self.scan_topic      = str(gp("scan_topic").value)
        self.front_fov_deg   = float(gp("front_fov_deg").value)
        self.angle_offset    = math.radians(float(gp("angle_offset_deg").value))
        self.stop_dist       = float(gp("stop_distance").value)
        self.caution_dist    = float(gp("caution_distance").value)
        self.period          = float(gp("decision_period").value)
        self.min_valid       = float(gp("min_valid").value)
        self.max_valid       = float(gp("max_valid").value)
        self.watchdog        = float(gp("watchdog_timeout").value)
        self.left_bias       = float(gp("left_bias").value)
        self.right_bias      = float(gp("right_bias").value)
        self.status_period   = float(gp("status_period").value)
        self.do_selftest     = bool(gp("startup_selftest").value)
        self.selftest_ms     = int(gp("selftest_ms").value)

        # 상태
        self.motor = Motor(self)
        self.last_scan: Optional[LaserScan] = None
        self.last_scan_ts = 0.0
        self._scan_count = 0
        self._last_count_ts = time.time()
        self._last_status_log = 0.0
        self._last_min = None

        # 구독: SENSOR_DATA QoS
        qos = QoSPresetProfiles.SENSOR_DATA.value
        self.sub = self.create_subscription(LaserScan, self.scan_topic, self.cb_scan, qos)

        # 주기 루프
        self.timer = self.create_timer(self.period, self.loop)

        if not os.path.exists(GPIOSET_PATH):
            self.get_logger().warn(f"{GPIOSET_PATH} 없음. `sudo apt install gpiod` 필요.")
        self.get_logger().info(f"FrontArcAvoid 시작 | topic={self.scan_topic} | QoS=SENSOR_DATA")

        # 자가진단(아주 짧게) 후 반드시 정지
        if self.do_selftest:
            self.get_logger().info("자가진단 시작")
            self.motor.set_left();  time.sleep(self.selftest_ms/1000.0)
            self.motor.set_right(); time.sleep(self.selftest_ms/1000.0)
            self.motor.set_forward(); time.sleep(0.3)
            self.motor.set_stop()
            self.get_logger().info("자가진단 종료")

    # 라이다 콜백
    def cb_scan(self, msg: LaserScan):
        self.last_scan = msg
        self.last_scan_ts = time.time()
        self._scan_count += 1
        # 1초마다 수신 속도 표시
        if (self.last_scan_ts - self._last_count_ts) >= 1.0:
            self.get_logger().info(f"{self.scan_topic} 수신중: {self._scan_count} msgs/s")
            self._last_count_ts = self.last_scan_ts
            self._scan_count = 0

    # 전방 평가
    def _eval_front(self, scan: LaserScan) -> Tuple[float,float,Optional[float]]:
        a_min = float(scan.angle_min)
        inc   = float(scan.angle_increment)
        half  = math.radians(self.front_fov_deg/2.0)
        eff_max = min(self.max_valid, float(scan.range_max) if math.isfinite(scan.range_max) else self.max_valid)

        Lvals, Rvals = [], []
        dmin = +1e9
        for i, d in enumerate(scan.ranges):
            if not (d is not None and math.isfinite(d) and self.min_valid < d < eff_max):
                continue
            ang = a_min + i*inc
            ang_rel = ang - self.angle_offset
            if ang_rel < -half or ang_rel > +half:
                continue
            dmin = min(dmin, d)
            (Lvals if ang_rel >= 0 else Rvals).append(d) # CCW(+각도)가 '왼쪽'이라는 전제에 맞춤


        if dmin == +1e9:
            return 0.0,0.0,None
        L = sum(Lvals)/len(Lvals) if Lvals else 0.0
        R = sum(Rvals)/len(Rvals) if Rvals else 0.0
        return L, R, dmin

    # 상태 로그(정지 포함 항상)
    def _heartbeat(self, now: float):
        if (now - self._last_status_log) < self.status_period:
            return
        self._last_status_log = now
        cmd = self.motor.last_cmd
        age = now - self.last_scan_ts if self.last_scan_ts else float('inf')
        min_txt = f"{self._last_min:.2f}m" if self._last_min is not None else "None"
        self.get_logger().info(f"모터: { {'forward':'직진중','left':'좌회전중','right':'우회전중','backward':'후진중','stop':'정지'}.get(cmd,cmd) } | min={min_txt} | scan_age={age:.2f}s | msgs/s(last)=~{self._approx_msgs_per_sec():.1f}")

    def _approx_msgs_per_sec(self) -> float:
        # 대략적인 최근 수신률: 1초 창으로 갱신 중이므로 바로 계산 어려움 → 표시용 0.0/1.0 수준
        # 더 정확히 하려면 deque로 타임스탬프를 보관해 이동평균을 내도 됨
        return 0.0  # 간단히 표시만. 필요하면 개선.

    # 메인 루프
    def loop(self):
        now = time.time()

        # 항상 heartbeat 출력(정지 포함)
        self._heartbeat(now)

        # 워치독: 스캔 끊기면 항상 STOP
        if (now - self.last_scan_ts) > self.watchdog or self.last_scan is None:
            if self.motor.last_cmd != "stop":
                self.get_logger().warn("LiDAR 스캔 없음/끊김 → 정지")
                self.motor.set_stop()
            return

        # 전방 평가
        L, R, dmin = self._eval_front(self.last_scan)
        self._last_min = dmin

        # 유효 데이터 없으면 STOP
        if dmin is None:
            if self.motor.last_cmd != "stop":
                self.get_logger().warn("전방 유효데이터 없음 → 정지")
                self.motor.set_stop()
            return

        # 라이다 기반 의사결정
        self.get_logger().info(f"[L / R] L: {L:.2f} | R: {R:.2f}")
        if dmin < self.stop_dist:
            # if (L*self.left_bias) == (R*self.right_bias):
            #     if self.motor.last_cmd != "stop":
            #         self.get_logger().info(f"[DECIDE] 근접 {dmin:.2f}m → 정지")
            #     self.motor.set_stop()
            if (L*self.left_bias) > (R*self.right_bias):
                if self.motor.last_cmd != "left":
                    self.get_logger().info(f"[DECIDE] 근접 {dmin:.2f}m → 좌회전")
                self.motor.set_left()
            else:
                if self.motor.last_cmd != "right":
                    self.get_logger().info(f"[DECIDE] 근접 {dmin:.2f}m → 우회전")
                self.motor.set_right()
        elif dmin >= self.caution_dist:
            if self.motor.last_cmd != "forward":
                self.get_logger().info(f"[DECIDE] 여유 {dmin:.2f}m → 직진")
            self.motor.set_forward()
        else:
            # if (L*self.left_bias) == (R*self.right_bias):
            #     if self.motor.last_cmd != "stop":
            #         self.get_logger().info(f"[DECIDE] 경계 {dmin:.2f}m → 정지")
            #     self.motor.set_stop()
            if (L*self.left_bias) >= (R*self.right_bias):
                if self.motor.last_cmd != "left":
                    self.get_logger().info(f"[DECIDE] 경계 {dmin:.2f}m → 좌회전(미세)")
                self.motor.set_left()
            else:
                if self.motor.last_cmd != "right":
                    self.get_logger().info(f"[DECIDE] 경계 {dmin:.2f}m → 우회전(미세)")
                self.motor.set_right()

    def destroy_node(self):
        try:
            self.motor.cleanup()
        finally:
            super().destroy_node()

def main():
    # if os.geteuid() != 0:
    #     print("루트 권한 필요. 예) sudo -E ros2 run my_lidar_subscriber avoid_drive", file=sys.stderr)
    #     sys.exit(1)
    rclpy.init()
    node = AvoidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info("정지 및 종료")
        node.motor.set_stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
