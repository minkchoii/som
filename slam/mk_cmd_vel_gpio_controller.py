#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import RPi.GPIO as GPIO
import time

# --- 핀 설정 ---
ENA = 12  # 왼쪽 속도 (PWM)
ENB = 13  # 오른쪽 속도 (PWM)
IN1, IN2 = 17, 27  # 왼쪽 방향
IN3, IN4 = 24, 23  # 오른쪽 방향

PWM_FREQ = 1000  # 1kHz
MIN_DUTY = 0      # 0~100%

# --- 유틸 ---
def clamp(val, min_val=-1.0, max_val=1.0):
    return max(min(val, max_val), min_val)

class CmdVelPWMFSM(Node):
    def __init__(self):
        super().__init__('cmd_vel_pwm_fsm')

        # GPIO 설정
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        for pin in [ENA, ENB, IN1, IN2, IN3, IN4]:
            GPIO.setup(pin, GPIO.OUT)

        self.pwm_left = GPIO.PWM(ENA, PWM_FREQ)
        self.pwm_right = GPIO.PWM(ENB, PWM_FREQ)
        self.pwm_left.start(0)
        self.pwm_right.start(0)

        # FSM 상태
        self.mode = 'IDLE'
        self.turning_start_time = None

        # ROS 구독
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.listener_callback,
            10)
        self.get_logger().info("✅ PWM FSM 제어 시작")

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        now = time.time()

        # --- 상태 전이 ---
        if abs(angular) > 0.1:
            # 회전 시작 감지
            if self.mode != 'TURNING':
                self.get_logger().info("🔁 회전 시작 → TURNING")
                self.mode = 'TURNING'
                self.turning_start_time = now
                self.set_motor_turn(angular)
            return

        if self.mode == 'TURNING':
            # 회전 후 정지로 전이
            if now - self.turning_start_time >= 1.0:
                self.get_logger().info("🛑 회전 종료 → WAIT_AFTER_TURN")
                self.mode = 'WAIT_AFTER_TURN'
                self.stop_motors()
                self.wait_start_time = now
            return

        if self.mode == 'WAIT_AFTER_TURN':
            if now - self.wait_start_time >= 1.0:
                self.get_logger().info("▶️ 정지 후 직진 가능 → FORWARD")
                self.mode = 'FORWARD'

        if abs(linear) > 0.1:
            # 전진/후진
            self.mode = 'FORWARD'
            self.set_motor_forward(linear)
        else:
            # 정지
            if self.mode != 'TURNING' and self.mode != 'WAIT_AFTER_TURN':
                self.mode = 'IDLE'
                self.stop_motors()

    # --- 동작 함수 ---
    def set_motor_forward(self, linear):
        speed = clamp(abs(linear), 0.0, 1.0)
        duty = speed * 100
        dir = linear > 0
        GPIO.output(IN1, GPIO.HIGH if dir else GPIO.LOW)
        GPIO.output(IN2, GPIO.LOW if dir else GPIO.HIGH)
        GPIO.output(IN3, GPIO.HIGH if dir else GPIO.LOW)
        GPIO.output(IN4, GPIO.LOW if dir else GPIO.HIGH)
        self.pwm_left.ChangeDutyCycle(duty)
        self.pwm_right.ChangeDutyCycle(duty)
        self.get_logger().info(f"🚀 {'전진' if dir else '후진'} PWM={duty:.1f}%")

    def set_motor_turn(self, angular):
        speed = clamp(abs(angular), 0.0, 1.0)
        duty = speed * 100
        left_dir = angular < 0  # 좌회전이면 왼쪽 후진, 오른쪽 전진
        right_dir = not left_dir
        GPIO.output(IN1, GPIO.HIGH if left_dir else GPIO.LOW)
        GPIO.output(IN2, GPIO.LOW if left_dir else GPIO.HIGH)
        GPIO.output(IN3, GPIO.HIGH if right_dir else GPIO.LOW)
        GPIO.output(IN4, GPIO.LOW if right_dir else GPIO.HIGH)
        self.pwm_left.ChangeDutyCycle(duty)
        self.pwm_right.ChangeDutyCycle(duty)
        self.get_logger().info(f"↪️ {'좌회전' if left_dir else '우회전'} PWM={duty:.1f}%")

    def stop_motors(self):
        GPIO.output(IN1, GPIO.LOW)
        GPIO.output(IN2, GPIO.LOW)
        GPIO.output(IN3, GPIO.LOW)
        GPIO.output(IN4, GPIO.LOW)
        self.pwm_left.ChangeDutyCycle(0)
        self.pwm_right.ChangeDutyCycle(0)

    def destroy_node(self):
        self.get_logger().info("🧹 정리 중: 모터 정지 및 GPIO 해제")
        self.stop_motors()
        self.pwm_left.stop()
        self.pwm_right.stop()
        GPIO.cleanup()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelPWMFSM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
