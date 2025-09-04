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
        
        # --- 상태 저장을 위한 변수 ---
        self.last_state_was_turning = False  # 직전 상태가 회전이었는지
        self.last_turn_direction = None      # 'left' 또는 'right'
        self.is_braking = False              # 제동 중 여부(프리/카운터 브레이크 가드)

        # --- 회전 종료 디바운스용 타임스탬프 ---
        self.angular_below_since = None      # abs(angular) <= DEAD_ZONE로 내려간 시점

        set_motor_state(0, 0, 0, 0, label="Initialize Stop")

    def listener_callback(self, msg: Twist):
        linear = msg.linear.x
        angular = msg.angular.z
        DEAD_ZONE = 0.1
        DEBOUNCE_SEC = 0.12  # 120ms – 회전 종료 디바운스

        now = time.monotonic()

        is_turning_cmd = abs(angular) > DEAD_ZONE
        is_moving_forward = linear > DEAD_ZONE

        # --- 회전 종료 디바운스 트래킹 ---
        if abs(angular) <= DEAD_ZONE:
            if self.angular_below_since is None:
                self.angular_below_since = now
        else:
            self.angular_below_since = None

        # --- 상태 초기화/정지 로직 (반대 제동 포함) ---
        if not is_turning_cmd and not is_moving_forward:
            # 회전을 막 끝냈고, 현재 제동 중이 아니며,
            # angular가 DEAD_ZONE 아래로 DEBOUNCE_SEC 연속 유지된 경우에만 반대 제동
            can_counter_brake = (
                self.last_state_was_turning and
                not self.is_braking and
                self.angular_below_since is not None and
                (now - self.angular_below_since) >= DEBOUNCE_SEC
            )

            if can_counter_brake:
                self.get_logger().info("🔄 회전 종료! 관성 상쇄를 위해 [반대 방향 제동]을 시작합니다.")
                self.is_braking = True
                if self.last_turn_direction == 'left':
                    set_motor_state(1, 0, 0, 1, label="Counter-Turn Right")
                    time.sleep(0.2)
                elif self.last_turn_direction == 'right':
                    set_motor_state(0, 1, 1, 0, label="Counter-Turn Left")
                    time.sleep(0.2)
                # 방향 정보가 없으면 안전하게 바로 정지
                self.get_logger().info("🛑 제동 완료. 정지합니다.")
                set_motor_state(0, 0, 0, 0, label="Stop after Counter-Turn")
                self.is_braking = False
            else:
                # 반대 제동 조건이 충분치 않으면 그냥 정지
                set_motor_state(0, 0, 0, 0, label="Stop")

            # 회전 상태 초기화
            self.last_state_was_turning = False
            self.last_turn_direction = None
            return

        # --- 주행 로직 ---
        # CASE 1: 고속 직진 중 회전 명령이 '처음으로' 들어온 경우
        if is_moving_forward and is_turning_cmd and not self.last_state_was_turning:
            self.get_logger().info("🚢 고속 회전 감지! [직선 제동]을 시작합니다.")
            self.is_braking = True  # 프리브레이크 동안 재제동 방지
            set_motor_state(0, 1, 0, 1, label="Pre-Turn Brake")
            time.sleep(0.5)
            self.is_braking = False
            self.get_logger().info("🛑 제동 완료. 회전을 시작합니다.")
            self.last_state_was_turning = True
            # 회전 시작 직후엔 디바운스 리셋
            self.angular_below_since = None

        # CASE 2: 회전 명령(제자리 회전 포함)
        if is_turning_cmd:
            if angular > DEAD_ZONE:  # 좌회전
                set_motor_state(0, 1, 1, 0, label="Turn Left")
                self.last_turn_direction = 'left'
            else:                    # 우회전
                set_motor_state(1, 0, 0, 1, label="Turn Right")
                self.last_turn_direction = 'right'
            self.last_state_was_turning = True
            self.is_braking = False  # 회전 중이면 제동 아님
            return

        # CASE 3: 직진 또는 후진 명령
        if linear > DEAD_ZONE:
            set_motor_state(1, 0, 1, 0, label="Forward")
            self.last_state_was_turning = False
            self.last_turn_direction = None
            self.is_braking = False
        elif linear < -DEAD_ZONE:
            set_motor_state(0, 1, 0, 1, label="Backward")
            self.last_state_was_turning = False
            self.last_turn_direction = None
            self.is_braking = False
        else:  # 데드존 이내일 경우 정지
            set_motor_state(0, 0, 0, 0, label="Stop")
            self.last_state_was_turning = False
            self.last_turn_direction = None
            self.is_braking = False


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
