#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
from enum import Enum, auto
import time

# --- (GPIO 설정 및 set_motor_state 함수는 동일) ---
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

class Phase(Enum):
    IDLE = auto()
    FORWARD = auto()
    TURNING = auto()
    PRE_TURN_BRAKE = auto()
    COUNTER_BRAKE = auto()
    BACKWARD = auto()
    STOPPED = auto()

class CmdVelToGpio(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_gpio_controller')

        # 파라미터/상수
        self.DEAD_ZONE = 0.10
        self.TURN_ENTER = 0.15     # 회전 진입 임계
        self.TURN_EXIT  = 0.07     # 회전 탈출 임계 (히스테리시스)
        self.PRE_BRAKE_MS = 400    # 직전 제동 시간(ms)
        self.COUNTER_BRAKE_MS = 180 # 반대 제동 시간(ms)
        self.RETRIGGER_COOLDOWN_MS = 300

        # 상태
        self.phase = Phase.STOPPED
        self.last_turn_dir = None   # 'left'/'right'
        self.last_change_ms = self.now_ms()
        self.cooldown_until = 0

        # 타이머 핸들
        self.timer_handle = None

        # ROS I/O
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel_smoothed', self.listener_callback, 30)

        self.get_logger().info("✅ /cmd_vel_smoothed 구독 시작 (GPIO 제어 준비 완료)")
        set_motor_state(0,0,0,0,"Init Stop")

    # 유틸
    def now_ms(self):
        return int(self.get_clock().now().nanoseconds/1e6)

    def set_phase(self, new_phase):
        self.phase = new_phase
        self.last_change_ms = self.now_ms()

    def cancel_timer(self):
        if self.timer_handle is not None:
            self.timer_handle.cancel()
            self.timer_handle = None

    # 모터 동작 프리셋
    def drive_stop(self, label="Stop"):
        set_motor_state(0,0,0,0,label)

    def drive_forward(self, label="Forward"):
        set_motor_state(1,0,1,0,label)

    def drive_backward(self, label="Backward"):
        set_motor_state(0,1,0,1,label)

    def turn_left_in_place(self, label="Turn Left"):
        set_motor_state(0,1,1,0,label)

    def turn_right_in_place(self, label="Turn Right"):
        set_motor_state(1,0,0,1,label)

    def forward_soft_left(self, label="Arc Left"):
        # 아크 턴(왼쪽 바퀴 정지, 오른쪽 전진) – 이진 제어에서 부드럽게 도는 방법
        set_motor_state(0,0,1,0,label)

    def forward_soft_right(self, label="Arc Right"):
        set_motor_state(1,0,0,0,label)

    # 비동기 전이
    def start_pre_turn_brake(self, direction):
        self.get_logger().info("🚢 고속 회전 감지! [직선 제동]을 시작합니다.")
        self.drive_backward("Pre-Turn Brake")  # 역전으로 브레이크
        self.set_phase(Phase.PRE_TURN_BRAKE)

        self.cancel_timer()
        self.timer_handle = self.create_timer(self.PRE_BRAKE_MS/1000.0,
                                              lambda: self.on_pre_brake_done(direction))

    def on_pre_brake_done(self, direction):
        self.cancel_timer()
        self.get_logger().info("🛑 제동 완료. 회전을 시작합니다.")
        if direction == 'left':
            self.turn_left_in_place()
        else:
            self.turn_right_in_place()
        self.last_turn_dir = direction
        self.set_phase(Phase.TURNING)
        self.cooldown_until = self.now_ms() + self.RETRIGGER_COOLDOWN_MS

    def start_counter_brake(self):
        # 호출 전: 반드시 전진 의도가 없을 때만 사용
        self.get_logger().info("🔄 회전 종료! 관성 상쇄를 위해 [반대 방향 제동]을 시작합니다.")
        if self.last_turn_dir == 'left':
            self.turn_right_in_place("Counter-Turn Right")
        elif self.last_turn_dir == 'right':
            self.turn_left_in_place("Counter-Turn Left")
        self.set_phase(Phase.COUNTER_BRAKE)

        self.cancel_timer()
        self.timer_handle = self.create_timer(self.COUNTER_BRAKE_MS/1000.0,
                                              self.on_counter_brake_done)

    def on_counter_brake_done(self):
        self.cancel_timer()
        self.get_logger().info("🛑 제동 완료. 정지합니다.")
        self.drive_stop("Stop after Counter-Turn")
        self.last_turn_dir = None
        self.set_phase(Phase.STOPPED)
        self.cooldown_until = self.now_ms() + self.RETRIGGER_COOLDOWN_MS

    # 메인 콜백(논블로킹)
    def listener_callback(self, msg: Twist):
        linear  = msg.linear.x
        angular = msg.angular.z

        abs_ang = abs(angular)
        now = self.now_ms()

        # 히스테리시스 판정
        turning_intent = (abs_ang > self.TURN_ENTER) or \
                         (self.phase == Phase.TURNING and abs_ang > self.TURN_EXIT)

        moving_fwd  = linear > self.DEAD_ZONE
        moving_back = linear < -self.DEAD_ZONE

        # 쿨다운 중 재트리거 방지
        in_cooldown = now < self.cooldown_until

        # 1) 후진 명령은 항상 최우선
        if moving_back:
            self.cancel_timer()
            self.drive_backward()
            self.set_phase(Phase.BACKWARD)
            self.last_turn_dir = None
            return

        # 2) 회전 의도 존재
        if turning_intent:
            # 전진 동시 요청이면: 아크 턴으로 처리(전진보다 회전 의도에 가중치)
            if moving_fwd and self.phase not in (Phase.PRE_TURN_BRAKE, Phase.TURNING):
                # 고속 → 회전 첫 진입: 프리브레이크 후 제자리 회전
                if not in_cooldown:
                    direction = 'left' if angular > 0 else 'right'
                    self.start_pre_turn_brake(direction)
                return

            # 이미 회전 중이면 유지
            if self.phase == Phase.TURNING:
                # 방향 갱신(좌↔우 변경 시 즉시 반영)
                desired_dir = 'left' if angular > 0 else 'right'
                if desired_dir != self.last_turn_dir and not in_cooldown:
                    if desired_dir == 'left':
                        self.turn_left_in_place("Turn Dir Switch->Left")
                    else:
                        self.turn_right_in_place("Turn Dir Switch->Right")
                    self.last_turn_dir = desired_dir
                return

            # 전진+회전은 낮은 속도의 아크 턴으로 (콜백 즉시 응답)
            if moving_fwd and self.phase == Phase.FORWARD:
                if angular > 0:
                    self.forward_soft_left()
                else:
                    self.forward_soft_right()
                return

        # 3) 회전 의도 없음
        if not turning_intent:
            # 회전에서 벗어난 경우: 전진 명령이 살아 있으면 **반대 제동 스킵**
            if self.phase in (Phase.PRE_TURN_BRAKE, Phase.TURNING, Phase.COUNTER_BRAKE):
                if moving_fwd:
                    self.cancel_timer()
                    self.drive_forward("Resume Forward (no counter)")
                    self.set_phase(Phase.FORWARD)
                    self.last_turn_dir = None
                    return
                else:
                    # 정지 의도일 때만 반대 제동
                    if self.phase != Phase.COUNTER_BRAKE and not in_cooldown:
                        self.start_counter_brake()
                    return

            # 일반 전진/정지
            if moving_fwd:
                if self.phase != Phase.FORWARD:
                    self.cancel_timer()
                    self.drive_forward()
                    self.set_phase(Phase.FORWARD)
                return
            else:
                if self.phase != Phase.STOPPED:
                    self.cancel_timer()
                    self.drive_stop()
                    self.set_phase(Phase.STOPPED)
                return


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
