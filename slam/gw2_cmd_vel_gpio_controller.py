#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import subprocess
import time

# --- GPIO 설정 ---
CHIP = 'gpiochip4'
GPIOSET_PATH = '/usr/bin/gpioset'

MOTOR_A_FRONT = 19
MOTOR_A_BACK  = 26
MOTOR_B_FRONT = 21
MOTOR_B_BACK  = 20

def set_motor_state(a_f, a_b, b_f, b_b, label=""):
    cmd = [GPIOSET_PATH, CHIP,
           f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
           f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
    print(f"[GPIO] {label} → {cmd}")
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

# --- PID 클래스 ---
class PID:
    def __init__(self, kp=1.0, ki=0.0, kd=0.0, out_min=-1.0, out_max=1.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.integrator = 0.0
        self.prev_err = 0.0
        self.prev_t = None

    def step(self, sp, meas):
        now = time.time()
        if self.prev_t is None:
            self.prev_t = now
            return 0.0
        dt = now - self.prev_t
        err = sp - meas

        # PID 계산
        self.integrator += err * dt
        der = (err - self.prev_err) / dt if dt > 1e-3 else 0.0
        u = self.kp*err + self.ki*self.integrator + self.kd*der
        u = max(self.out_min, min(self.out_max, u))

        # 상태 저장
        self.prev_err = err
        self.prev_t = now
        return u

# --- ROS2 노드 ---
class PidBoatController(Node):
    def __init__(self):
        super().__init__('pid_boat_controller')

        # PID 컨트롤러
        self.pid_v = PID(kp=1.0, ki=0.1, kd=0.05)  # 선속도 PID
        self.pid_w = PID(kp=1.2, ki=0.05, kd=0.02) # 각속도 PID

        # 보트 폭(차동구동용)
        self.track_width = 0.15  # [m]

        # 보정 값
        self.L_GAIN = 1.05   # 왼쪽 모터 보정 (1.0 ~ 1.2 정도 테스트)
        self.R_GAIN = 0.95   # 오른쪽 모터 보정 (0.8 ~ 1.0 정도 테스트)
        self.min_eff = 0.3   # 최소 유효 출력 (30%)
        self.deadzone = 0.1  # 출력이 0.1 이하이면 무시

        # 목표/측정 속도
        self.v_cmd, self.w_cmd = 0.0, 0.0
        self.v_meas, self.w_meas = 0.0, 0.0

        # ROS2 구독
        self.sub_cmd = self.create_subscription(Twist, "/cmd_vel_nav", self.cb_cmd, 10)
        self.sub_odom = self.create_subscription(Odometry, "/odom", self.cb_odom, 10)

        # 주기적 제어 루프
        self.timer = self.create_timer(0.1, self.control_loop)  # 10Hz

        self.get_logger().info("✅ PID 기반 보트 제어 노드 시작")

    def cb_cmd(self, msg: Twist):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z
        self.get_logger().info(f"📥 /cmd_vel_nav: v_cmd={self.v_cmd:.2f}, w_cmd={self.w_cmd:.2f}")

    def cb_odom(self, msg: Odometry):
        self.v_meas = msg.twist.twist.linear.x
        self.w_meas = msg.twist.twist.angular.z

    def control_loop(self):
        # PID 계산
        u_v = self.pid_v.step(self.v_cmd, self.v_meas)
        u_w = self.pid_w.step(self.w_cmd, self.w_meas)

        # 차동구동 변환
        left = u_v - (self.track_width/2)*u_w
        right = u_v + (self.track_width/2)*u_w

        # 좌우 게인 보정
        left *= self.L_GAIN
        right *= self.R_GAIN

        # 최소 유효 듀티 보정
        left = self.apply_deadzone(left)
        right = self.apply_deadzone(right)

        # 모터 출력
        self.set_motor(left, right)

    def apply_deadzone(self, val):
        if abs(val) < self.deadzone:
            return 0.0
        # 선형 스케일링: deadzone~1 → min_eff~1
        sign = 1 if val > 0 else -1
        scaled = (abs(val) - self.deadzone) / (1.0 - self.deadzone)
        return sign * (self.min_eff + (1.0 - self.min_eff) * scaled)

    def set_motor(self, left, right):
        # GPIO 방식은 듀티 못 쓰고 방향만 전달됨 → 여기선 방향만
        a_f = a_b = b_f = b_b = 0
        if left > 0:   a_f = 1
        elif left < 0: a_b = 1
        if right > 0:  b_f = 1
        elif right < 0:b_b = 1

        set_motor_state(a_f, a_b, b_f, b_b, label=f"L:{left:.2f} R:{right:.2f}")

def main(args=None):
    rclpy.init(args=args)
    node = PidBoatController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n⛔ Ctrl+C detected → 모터 정지")
        set_motor_state(0,0,0,0,"Emergency Stop")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        # 혹시라도 안전을 위해 한 번 더 정지 명령
        set_motor_state(0,0,0,0,"Final Stop")

if __name__ == "__main__":
    main()
