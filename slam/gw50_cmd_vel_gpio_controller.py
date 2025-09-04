#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
import time

# ----------------------------------------------------------------
# GPIO 설정
# ----------------------------------------------------------------
# 라즈베리파이 버전에 따라 'gpiochip0' 또는 'gpiochip4' 등을 사용하세요.
# 터미널에서 `gpioinfo` 명령으로 칩 이름을 확인할 수 있습니다.
CHIP = 'gpiochip4'
GPIOSET_PATH = '/usr/bin/gpioset'

# ----------------------------------------------------------------
# 모터 핀 설정 (BCM 번호 기준)
# ----------------------------------------------------------------
MOTOR_A_FRONT = 19  # 왼쪽 모터 정방향
MOTOR_A_BACK  = 26  # 왼쪽 모터 역방향
MOTOR_B_FRONT = 21  # 오른쪽 모터 정방향
MOTOR_B_BACK  = 20  # 오른쪽 모터 역방향

def set_motor_state(a_f, a_b, b_f, b_b, label=""):
    """gpioset 명령으로 4개의 모터 핀 상태를 설정합니다."""
    try:
        cmd = [GPIOSET_PATH, CHIP,
               f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
               f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError as e:
        print(f"❌ GPIO 설정에 실패했습니다: {e}")
    except FileNotFoundError:
        print(f"❌ '{GPIOSET_PATH}' 명령을 찾을 수 없습니다. libgpiod-tools가 설치되었는지 확인하세요.")

class CmdVelToGpio(Node):
    """
    /cmd_vel_nav 토픽을 구독하여 Nav2의 명령을 GPIO 신호로 변환하는 노드.
    고속 직진 중 회전 시 능동 제동(Active Braking) 기능을 포함합니다.
    """
    def __init__(self):
        super().__init__('cmd_vel_to_gpio_controller')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_smoothed',
            self.listener_callback,
            10)
        self.get_logger().info("✅ /cmd_vel_nav 구독 시작 (GPIO 제어 준비 완료)")
        
        # 직전 상태가 회전이었는지 기억하는 변수
        self.last_state_was_turning = False

        # 노드 시작 시 모터 정지
        set_motor_state(0, 0, 0, 0, label="Initialize Stop")

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        DEAD_ZONE = 0.1
        
        is_turning_cmd = abs(angular) > DEAD_ZONE
        is_moving_forward = linear > DEAD_ZONE

        # CASE 1: 고속 직진 중 회전 명령이 '처음으로' 들어온 경우 -> [직선 제동] 후 회전
        if is_moving_forward and is_turning_cmd and not self.last_state_was_turning:
            self.get_logger().info("🚢 고속 회전 감지! [직선 제동]을 시작합니다.")
            set_motor_state(0, 1, 0, 1, label="Pre-Turn Brake")
            time.sleep(0.5)
            
            self.get_logger().info("🛑 제동 완료. 회전을 시작합니다.")
            if angular > DEAD_ZONE: # 좌회전
                set_motor_state(0, 1, 1, 0, label="Turn Left")
            else: # 우회전
                set_motor_state(1, 0, 0, 1, label="Turn Right")
            
            self.last_state_was_turning = True

        # CASE 2: 그 외 모든 일반적인 경우 (Nav2의 명령을 그대로 따름)
        else:
            # 현재 명령이 회전이 아닐 경우, 다음을 위해 상태를 리셋
            if not is_turning_cmd:
                self.last_state_was_turning = False
            else:
                 self.last_state_was_turning = True

            # Nav2가 보내는 명령을 그대로 모터에 전달
            if linear > DEAD_ZONE:
                set_motor_state(1, 0, 1, 0, label="Forward")
            elif linear < -DEAD_ZONE:
                set_motor_state(0, 1, 0, 1, label="Backward")
            elif angular > DEAD_ZONE:
                set_motor_state(0, 1, 1, 0, label="Turn Left (in-place)")
            elif angular < -DEAD_ZONE:
                set_motor_state(1, 0, 0, 1, label="Turn Right (in-place)")
            else:
                set_motor_state(0, 0, 0, 0, label="Stop")


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToGpio()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('🛑 키보드 인터럽트로 노드를 종료합니다.')
    finally:
        node.get_logger().info('🔌 모터를 정지하고 노드를 종료합니다.')
        set_motor_state(0, 0, 0, 0, label="Shutdown Stop")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
