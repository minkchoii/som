#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess

CHIP = 'gpiochip4'
GPIOSET_PATH = '/usr/bin/gpioset'

MOTOR_A_FRONT = 17
MOTOR_A_BACK  = 27
MOTOR_B_FRONT = 24
MOTOR_B_BACK  = 23

def set_motor_state(a_f, a_b, b_f, b_b, label=""):
    cmd = [GPIOSET_PATH, CHIP,
           f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
           f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
    print(f"[GPIO] {label} → {cmd}")  # ✅ 콘솔 디버깅용 출력
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

class CmdVelToGpio(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_gpio')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.listener_callback,
            10)
        self.subscription
        self.get_logger().info("✅ /cmd_vel 구독 시작 (GPIO 제어 준비 완료)")

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        self.get_logger().info(f"📥 수신한 /cmd_vel: linear.x = {linear:.2f}, angular.z = {angular:.2f}")

        if linear > 0.1:
            set_motor_state(1, 0, 1, 0, label="Forward")
        elif linear < -0.1:
            set_motor_state(0, 1, 0, 1, label="Backward")
        elif angular > 0.1:
            set_motor_state(1, 0, 0, 1, label="Turn Right")
        elif angular < -0.1:
            set_motor_state(0, 1, 1, 0, label="Turn Left")
        else:
            set_motor_state(0, 0, 0, 0, label="Stop")

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToGpio()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
