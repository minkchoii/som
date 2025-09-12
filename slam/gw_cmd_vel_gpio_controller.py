#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
import time  # 딜레이를 위해 time 모듈 추가

# --- (GPIO 설정 및 set_motor_state 함수는 이전과 동일) ---
CHIP = 'gpiochip4'
GPIOSET_PATH = '/usr/bin/gpioset'
MOTOR_A_FRONT = 19
MOTOR_A_BACK  = 26
MOTOR_B_FRONT = 21
MOTOR_B_BACK  = 20

def set_motor_state(a_f, a_b, b_f, b_b, label=""):
    try:
        cmd = [GPIOSET_PATH, CHIP,
               f"{MOTOR_A_FRONT}={a_f}", f"{MOTOR_A_BACK}={a_b}",
               f"{MOTOR_B_FRONT}={b_f}", f"{MOTOR_B_BACK}={b_b}"]
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except subprocess.CalledProcessError as e:
        print(f"❌ GPIO 설정에 실패했습니다: {e}")
    except FileNotFoundError:
        print(f"❌ '{GPIOSET_PATH}' 명령을 찾을 수 없습니다.")

class CmdVelToGpio(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_gpio_controller')
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_smoothed',
            self.listener_callback,
            10)
        self.get_logger().info("✅ /cmd_vel_nav 구독 시작 (GPIO 제어 준비 완료)")
        set_motor_state(0, 0, 0, 0, label="Initialize Stop")
        # 이전 상태를 기억하기 위한 변수. 0: 정지/직선, 1: 회전
        self.last_state_was_turning = False 

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        DEAD_ZONE = 0.1
        
        # --- 수정된 로직 시작 ---

        is_turning_cmd = abs(angular) > DEAD_ZONE
        is_moving_forward = linear > DEAD_ZONE

        # CASE 1: 고속 직진 중 회전 명령이 '처음으로' 들어온 경우
        if is_moving_forward and is_turning_cmd and not self.last_state_was_turning:
            self.get_logger().info("🚢 고속 회전 감지! 능동 제동을 시작합니다.")
            
            # 1. 역추진으로 0.5초간 긴급 제동
            set_motor_state(0, 1, 0, 1, label="Pre-Turn Brake")
            time.sleep(0.5)
            
            # 2. 제동 후 본래의 회전 명령 수행
            self.get_logger().info("🛑 제동 완료. 회전을 시작합니다.")
            if angular > DEAD_ZONE: # 좌회전
                set_motor_state(0, 1, 1, 0, label="Turn Left")
            else: # 우회전
                set_motor_state(1, 0, 0, 1, label="Turn Right")
            
            self.last_state_was_turning = True # 현재 회전 중임을 기록

        # CASE 2: 그 외 모든 일반적인 경우 (직진, 후진, 제자리 회전, 정지)
        else:
            if not is_turning_cmd:
                self.last_state_was_turning = False # 회전이 끝났음을 기록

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
