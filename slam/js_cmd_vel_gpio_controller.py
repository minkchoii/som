#!/usr/bin/env python3
import rclpy, subprocess
from rclpy.node import Node
from geometry_msgs.msg import Twist
from enum import IntEnum

# ===== 튜닝 =====
CTRL_HZ = 30.0
DEADBAND_LIN = 0.08
DEADBAND_ANG = 0.08
HOLD_MS = 180                 # 상태 최소 유지
REVERSE_DEADTIME_MS = 80      # 정/역 전환 안전시간
WATCHDOG_MS = 1500

# ★ 회전 전/후 강제 정지 시간(ms)
PRE_TURN_STOP_MS  = 200       # 직진/후진 → 회전 들어가기 전
POST_TURN_STOP_MS = 200       # 회전 끝내고 직진/후진 들어가기 전
TURN_TO_TURN_STOP_MS = 150    # 좌회전 ↔ 우회전 전환 시

# ===== GPIO =====
CHIP = 'gpiochip4'
GPIOSET = '/usr/bin/gpioset'
A_F, A_B = 19, 26
B_F, B_B = 21, 20

def gpioset(a_f, a_b, b_f, b_b, label=""):
    cmd = [GPIOSET, CHIP, f"{A_F}={a_f}", f"{A_B}={a_b}", f"{B_F}={b_f}", f"{B_B}={b_b}"]
    print(f"[GPIO] {label} -> {cmd}")
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

class Mode(IntEnum):
    STOP=0; FWD=1; BWD=2; LEFT=3; RIGHT=4

def is_drive(m):   return m in (Mode.FWD, Mode.BWD)
def is_turn(m):    return m in (Mode.LEFT, Mode.RIGHT)
def is_reverse_pair(a,b): return (a==Mode.FWD and b==Mode.BWD) or (a==Mode.BWD and b==Mode.FWD)
def is_turn_swap(a,b):    return (a==Mode.LEFT and b==Mode.RIGHT) or (a==Mode.RIGHT and b==Mode.LEFT)

def pick_mode(v, w):
    # 데드밴드
    if abs(v) < DEADBAND_LIN: v = 0.0
    if abs(w) < DEADBAND_ANG: w = 0.0
    if v > 0:   return Mode.FWD
    if v < 0:   return Mode.BWD
    if w > 0:   return Mode.RIGHT
    if w < 0:   return Mode.LEFT
    return Mode.STOP

def mode_pins(m: Mode):
    if m == Mode.FWD:   return (1,0, 1,0), "FWD"
    if m == Mode.BWD:   return (0,1, 0,1), "BWD"
    if m == Mode.RIGHT: return (1,0, 0,1), "RIGHT"
    if m == Mode.LEFT:  return (0,1, 1,0), "LEFT"
    return (0,0, 0,0), "STOP"

class BoatCtl(Node):
    def __init__(self):
        super().__init__('gpio_cmdvel_turnstops')

        # cmd_vel 계열 자동 선택
        topics = ['/cmd_vel_smoothed', '/cmd_vel_nav', '/cmd_vel']
        self.sub = None
        for t in topics:
            try:
                self.sub = self.create_subscription(Twist, t, self.cb, 10)
                self.in_topic = t
                self.get_logger().info(f"Subscribing: {t}")
                break
            except Exception as e:
                self.get_logger().warn(f"Subscribe fail {t}: {e}")
        if not self.sub:
            raise RuntimeError("No cmd_vel-like topic found")

        self.desired = Mode.STOP        # 원하는 모드(입력 기반)
        self.current = Mode.STOP        # 실제 출력된 모드
        self.last_input_ms = self.now_ms()

        # 타이밍 컨트롤
        self.hold_until = 0             # 일반 hold (채터링 방지)
        self.rev_until  = 0             # 정/역 전환 데드타임
        self.stop_until = 0             # 회전 전/후 강제 STOP 타이머
        self.pending_after_stop = None  # STOP 이후 적용할 '대상 모드'

        self.timer = self.create_timer(1.0/CTRL_HZ, self.loop)
        gpioset(0,0,0,0,"INIT")

    def now_ms(self):
        return int(self.get_clock().now().nanoseconds/1_000_000)

    def cb(self, msg: Twist):
        self.last_input_ms = self.now_ms()
        v, w = msg.linear.x, msg.angular.z
        want = pick_mode(v, w)
        self.desired = want
        self.get_logger().info(f"cmd: v={v:.2f}, w={w:.2f} -> desired {want.name}")

    def loop(self):
        now = self.now_ms()

        # 1) 워치독: 입력 없으면 정지
        if now - self.last_input_ms > WATCHDOG_MS:
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"WD STOP")
                self.current = Mode.STOP
            # 대기 중이던 전환도 취소
            self.pending_after_stop = None
            return

        # 2) STOP 강제 구간(회전 전/후)
        if now < self.stop_until:
            # 강제 정지 유지
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"TURN-STOP HOLD")
                self.current = Mode.STOP
            return

        # 3) STOP 타이머가 끝났고, 대기 중 전환이 있으면 적용
        if self.pending_after_stop is not None:
            next_mode = self.pending_after_stop
            pins, label = mode_pins(next_mode)
            gpioset(*pins, f"APPLY AFTER STOP -> {label}")
            self.current = next_mode
            self.pending_after_stop = None
            self.hold_until = now + HOLD_MS
            return

        # 4) 일반 hold 시간 동안은 유지
        if now < self.hold_until:
            return

        next_mode = self.desired

        # 같으면 아무것도 안 함
        if next_mode == self.current:
            return

        # 5) 정↔역 전환 보호
        if is_reverse_pair(self.current, next_mode):
            gpioset(0,0,0,0,"ENTER REV-DEADTIME")
            self.current = Mode.STOP
            self.rev_until = now + REVERSE_DEADTIME_MS
            self.hold_until = self.rev_until
            self.pending_after_stop = None
            return

        if now < self.rev_until:
            # 역전 데드타임 유지 중이면 STOP 유지
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"REV-DEADTIME HOLD")
                self.current = Mode.STOP
            return

        # 6) ★ 회전 전/후 강제 STOP 삽입 로직
        #   - drive(FWD/BWD) -> turn(LEFT/RIGHT) : PRE_TURN_STOP_MS
        #   - turn -> drive : POST_TURN_STOP_MS
        #   - turn(left) <-> turn(right) : TURN_TO_TURN_STOP_MS
        if is_drive(self.current) and is_turn(next_mode):
            # 회전 들어가기 전 정지
            self.pending_after_stop = next_mode
            self.stop_until = now + PRE_TURN_STOP_MS
            gpioset(0,0,0,0,"PRE-TURN STOP")
            self.current = Mode.STOP
            return

        if is_turn(self.current) and is_drive(next_mode):
            # 회전 끝내고 직진/후진 가기 전 정지
            self.pending_after_stop = next_mode
            self.stop_until = now + POST_TURN_STOP_MS
            gpioset(0,0,0,0,"POST-TURN STOP")
            self.current = Mode.STOP
            return

        if is_turn_swap(self.current, next_mode):
            # 좌↔우 회전 전환도 잠깐 정지
            self.pending_after_stop = next_mode
            self.stop_until = now + TURN_TO_TURN_STOP_MS
            gpioset(0,0,0,0,"TURN↔TURN STOP")
            self.current = Mode.STOP
            return

        # 7) 위 경우가 아니면 바로 적용(직진<->직진, 후진<->후진 등)
        pins, label = mode_pins(next_mode)
        gpioset(*pins, f"APPLY {label}")
        self.current = next_mode
        self.hold_until = now + HOLD_MS

def main():
    rclpy.init()
    node = BoatCtl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
