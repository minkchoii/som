#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess

# --- (GPIO 설정 및 set_motor_state 함수는 이전과 동일) ---
CHIP = 'gpiochip4'
GPIOSET_PATH = '/usr/bin/gpioset'
MOTOR_A_FRONT = 19
MOTOR_A_BACK  = 26
MOTOR_B_FRONT = 21
MOTOR_B_BACK  = 20
DEAD_ZONE = 0.1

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
        
        # ⚙️ 1. 상태(State) 변수 정의
        self.STATE_NORMAL = "NORMAL"
        self.STATE_BRAKING = "BRAKING"
        self.STATE_POST_BRAKE_TURN = "POST_BRAKE_TURN"
        self.current_state = self.STATE_NORMAL

        # ⚙️ 2. 타이머 관련 변수 초기화
        self.brake_start_time = 0.0
        self.BRAKE_DURATION = 0.4  # 제동 시간 0.4초로 설정

        # ⚙️ 3. 최신 Twist 메시지를 저장할 변수
        self.latest_twist_msg = Twist()
        self.last_linear_x_before_brake = 0.0

        # ⚙️ 4. 0.05초 (20Hz) 주기로 timer_callback 함수를 실행하는 타이머 생성
        self.timer = self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info("✅ /cmd_vel_smoothed 구독 및 상태 머신 준비 완료")
        set_motor_state(0, 0, 0, 0, label="Initialize Stop")

    def listener_callback(self, msg: Twist):
        """
        이 콜백은 오직 최신 주행 명령을 받고 상태를 변경할지 '결정'만 합니다.
        time.sleep() 이나 모터 제어는 여기서 절대 하지 않습니다.
        """
        is_currently_moving_forward = self.latest_twist_msg.linear.x > DEAD_ZONE
        is_new_cmd_turning = abs(msg.angular.z) > DEAD_ZONE
        is_new_cmd_forward = msg.linear.x > DEAD_ZONE

        # CASE: 고속 직진 중 회전 명령이 '처음으로' 들어온 경우
        if self.current_state == self.STATE_NORMAL and is_currently_moving_forward and is_new_cmd_turning and is_new_cmd_forward:
            self.get_logger().info(f"🚢 고속 회전 감지! 상태를 '{self.STATE_BRAKING}'으로 변경합니다.")
            self.current_state = self.STATE_BRAKING
            self.brake_start_time = self.get_clock().now().nanoseconds / 1e9  # 제동 시작 시간 기록
        
        # 항상 최신 명령을 저장
        self.latest_twist_msg = msg

    def timer_callback(self):
        """
        이 타이머 콜백은 0.05초마다 실행되며, '현재 상태'에 따라 실제 모터를 제어합니다.
        """
        # 🛑 상태 1: 능동 제동 중
        if self.current_state == self.STATE_BRAKING:
            set_motor_state(0, 1, 0, 1, label="Braking") # 역추진 제동
            current_time = self.get_clock().now().nanoseconds / 1e9
            
            # 제동 시간이 다 되었는지 확인
            if current_time - self.brake_start_time >= self.BRAKE_DURATION:
                self.get_logger().info(f"🛑 제동 완료! 상태를 '{self.STATE_POST_BRAKE_TURN}'으로 변경합니다.")
                self.current_state = self.STATE_POST_BRAKE_TURN

        # ↪️ 상태 2: 제동 직후 회전 중
        elif self.current_state == self.STATE_POST_BRAKE_TURN:
            angular_z = self.latest_twist_msg.angular.z
            if angular_z > DEAD_ZONE: # 좌회전
                set_motor_state(0, 1, 1, 0, label="Post-Brake Turn Left")
            elif angular_z < -DEAD_ZONE: # 우회전
                set_motor_state(1, 0, 0, 1, label="Post-Brake Turn Right")
            
            # 만약 새로운 명령이 회전이 아니라면, 즉시 일반 상태로 복귀
            if abs(angular_z) < DEAD_ZONE:
                self.get_logger().info(f"🚦 회전 종료. 상태를 '{self.STATE_NORMAL}'으로 복귀합니다.")
                self.current_state = self.STATE_NORMAL

        # ➡️ 상태 3: 일반 주행
        elif self.current_state == self.STATE_NORMAL:
            linear_x = self.latest_twist_msg.linear.x
            angular_z = self.latest_twist_msg.angular.z
            
            # 기존 코드의 일반 주행 로직과 동일
            if linear_x > DEAD_ZONE and abs(angular_z) < DEAD_ZONE:
                set_motor_state(1, 0, 1, 0, label="Forward")
            elif linear_x < -DEAD_ZONE:
                set_motor_state(0, 1, 0, 1, label="Backward")
            elif angular_z > DEAD_ZONE:
                set_motor_state(0, 1, 1, 0, label="Turn Left (in-place)")
            elif angular_z < -DEAD_ZONE:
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
