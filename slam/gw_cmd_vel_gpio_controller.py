
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
import time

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
        self.get_logger().info("✅ /cmd_vel_smoothed 구독 시작 (GPIO 제어 준비 완료)")
        
        # --- 상태 저장을 위한 변수 추가 ---
        self.last_state_was_turning = False # 직전 상태가 회전이었는지 기억
        self.last_turn_direction = None     # 마지막 회전 방향('left' 또는 'right')을 기억

        set_motor_state(0, 0, 0, 0, label="Initialize Stop")

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        DEAD_ZONE = 0.3
        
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
                self.last_turn_direction = 'left' # 마지막 회전 방향 기록
            else: # 우회전
                set_motor_state(1, 0, 0, 1, label="Turn Right")
                self.last_turn_direction = 'right' # 마지막 회전 방향 기록
            
            self.last_state_was_turning = True

        # CASE 2: 회전을 멈추는 시점 -> [반대 방향 제동] 으로 회전 관성 상쇄 (새로 추가된 로직)
        elif self.last_state_was_turning and not is_turning_cmd:
            self.get_logger().info(f"🔄 회전 종료! 관성 상쇄를 위해 [반대 방향 제동]을 시작합니다.")
            
            if self.last_turn_direction == 'left': # 좌회전 중이었다면, 짧게 우회전
                set_motor_state(1, 0, 0, 1, label="Counter-Turn Right")
            elif self.last_turn_direction == 'right': # 우회전 중이었다면, 짧게 좌회전
                set_motor_state(0, 1, 1, 0, label="Counter-Turn Left")
            
            time.sleep(0.05) # 0.2초간 짧게 제동
            self.get_logger().info("🛑 제동 완료. 정지합니다.")
            set_motor_state(0, 0, 0, 0, label="Stop after Counter-Turn")
            
            # 상태 초기화
            self.last_state_was_turning = False
            self.last_turn_direction = None

        # CASE 3: 그 외 모든 일반적인 경우 (단순 직진, 후진, 제자리 회전, 정지)
        else:
            if is_turning_cmd: # 제자리 회전 시에도 상태 기록
                self.last_state_was_turning = True
                self.last_turn_direction = 'left' if angular > DEAD_ZONE else 'right'
            else: # 회전이 아닐 경우 상태 초기화
                 self.last_state_was_turning = False
                 self.last_turn_direction = None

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