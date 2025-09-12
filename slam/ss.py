#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cmd_vel → GPIO 제어 (관성 보정 포함)
- 회전 전/후 무조건 STOP (pre/post turn stop)
- 정/역 전환 데드타임
- 정지 시 '짧은 역방향 브레이크 펄스'(옵션)로 관성 미끄러짐 완화
- 주석/로그 풍부
- Ctrl+C 또는 노드 종료 시 반드시 모터 STOP

작성자: som + ChatGPT
ROS2: Jazzy 기준
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
from enum import IntEnum

# =========================
# 튜닝 파라미터 (필요시 조정)
# =========================
SPEED_SCALE = 0.6           # 전체 출력 비율 (0.0~1.0)
PWM_PERIOD_MS = 100         # PWM 주기(ms) : 50~200ms 권장

CTRL_HZ = 30.0              # 제어 루프 주기(Hz) : 20~50 권장
DEADBAND_LIN = 0.06         # 선속 데드밴드 (m/s)
DEADBAND_ANG = 0.06         # 각속 데드밴드 (rad/s)

# 회전 명령이 충분히 크면 '회전 우선'으로 해석 (직진 무시)
TURN_PRIORITY_TH = 0.3     # |angular.z| > 이면 회전 우선

# 채터링 방지: 상태 변경 후 최소 유지 시간(ms)
HOLD_MS = 160

# 정/역(전진↔후진) 전환 보호용 데드타임(ms)
REVERSE_DEADTIME_MS = 80

# 입력 끊겼을 때 안전정지용 워치독(ms)
WATCHDOG_MS = 1500

# ★ 회전 전/후 강제 STOP 시간(ms)
PRE_TURN_STOP_MS  = 100     # drive(FWD/BWD) → turn(LEFT/RIGHT)
POST_TURN_STOP_MS = 220     # turn → drive
TURN_SWAP_STOP_MS = 150     # LEFT ↔ RIGHT

# ★ 브레이크 펄스 (정지 시 짧게 역방향 구동하여 관성 줄이기)
BRAKE_MS = 80               # 0이면 끔 (권장 범위 0~120ms)

# =========================
# GPIO 핀/명령 설정 (libgpiod: gpioset)
# =========================
GPIOSET = '/usr/bin/gpioset'
CHIP    = 'gpiochip4'
A_F, A_B = 19, 26           # 모터 A: 전/후
B_F, B_B = 21, 20           # 모터 B: 전/후

def gpioset(a_f, a_b, b_f, b_b, label=""):
    """
    모터 핀을 원샷으로 설정.
    - 반드시 서로 반대 핀을 동시에 1로 두지 않는 구성만 사용.
    - label: 디버깅용 태그
    """
    cmd = [GPIOSET, CHIP, f"{A_F}={a_f}", f"{A_B}={a_b}", f"{B_F}={b_f}", f"{B_B}={b_b}"]
    print(f"[GPIO] {label} -> {cmd}")
    subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

class Mode(IntEnum):
    STOP=0; FWD=1; BWD=2; LEFT=3; RIGHT=4

def is_drive(m): return m in (Mode.FWD, Mode.BWD)
def is_turn(m):  return m in (Mode.LEFT, Mode.RIGHT)
def is_reverse_pair(a,b): return (a==Mode.FWD and b==Mode.BWD) or (a==Mode.BWD and b==Mode.FWD)
def is_turn_swap(a,b):    return (a==Mode.LEFT and b==Mode.RIGHT) or (a==Mode.RIGHT and b==Mode.LEFT)

def pins_for_mode(m: Mode):
    """각 모드 → 핀 상태 매핑"""
    if m == Mode.FWD:   return (1,0, 1,0), "FWD"
    if m == Mode.BWD:   return (0,1, 0,1), "BWD"
    if m == Mode.LEFT: return (1,0, 0,1), "LEFT"
    if m == Mode.RIGHT:  return (0,1, 1,0), "RIGHT"
    return (0,0, 0,0), "STOP"

def decide_desired_mode(lin, ang):
    """
    cmd_vel_smoothed를 받아서 '원하는 동작 상태'를 추출.
    - 데드밴드 적용
    - 회전 우선 규칙(관성/선회 반응 개선)
    """
    # 데드밴드
    if abs(lin) < DEADBAND_LIN: lin = 0.0
    if abs(ang) < DEADBAND_ANG: ang = 0.0

    if lin > 0.350:
        return Mode.FWD

    # 회전 우선
    if abs(ang) > TURN_PRIORITY_TH:
        return Mode.RIGHT if ang > 0 else Mode.LEFT

    # 회전 우선이 아닐 때 직진/후진
    if lin > 0:  return Mode.FWD
    if lin < 0:  return Mode.BWD
    return Mode.STOP

class CmdVelInertiaComp(Node):
    """
    상태머신 + 주기 타이머 기반 GPIO 제어
    - 콜백에서는 '원하는 상태'만 갱신
    - 실제 핀 출력은 control_loop에서만 수행
    """
    def __init__(self):
        super().__init__('cmdvel_inertia_comp')

        # cmd_vel 계열 토픽 자동 탐색 (smoothed → nav → 기본)
        topics = ['/cmd_vel_smoothed', '/cmd_vel_nav', '/cmd_vel']
        self.sub = None
        for t in topics:
            try:
                self.sub = self.create_subscription(Twist, t, self.cb_cmd, 20)
                self.in_topic = t
                self.get_logger().info(f"✅ Subscribing: {t}")
                break
            except Exception as e:
                self.get_logger().warn(f"Subscribe fail {t}: {e}")
        if not self.sub:
            raise RuntimeError("No cmd_vel-like topic available")

        # 상태 변수
        self.desired = Mode.STOP         # 입력 기반 '원하는' 모드
        self.current = Mode.STOP         # 실제로 적용된 모드

        # 타이밍 컨트롤(모두 ms 단위)
        self.hold_until = 0              # 채터링 방지용 최소 유지 종료 시각
        self.rev_until = 0               # 정↔역 전환 데드타임 종료 시각
        self.stop_until = 0              # 회전 전/후 강제 STOP 종료 시각
        self.pending_after_stop = None   # STOP 끝나고 적용할 다음 모드

        self.brake_until = 0             # 브레이크 펄스 종료 시각 (정지 시 역방향 짧게)
        self.brake_mode  = None          # 브레이크에 사용할 반대 방향 모드

        self.last_input_ms = self.now_ms()  # 워치독

        # 제어 루프 타이머
        self.timer = self.create_timer(1.0/CTRL_HZ, self.control_loop)

        # 초기 STOP
        gpioset(0,0,0,0,"INIT")

    # ---- 유틸 ----
    def now_ms(self):
        return int(self.get_clock().now().nanoseconds/1_000_000)

    # ---- 콜백: 원하는 모드 갱신만 ----
    def cb_cmd(self, msg: Twist):
        self.last_input_ms = self.now_ms()
        v, w = msg.linear.x, msg.angular.z
        want = decide_desired_mode(v, w)
        self.desired = want
        self.get_logger().info(f"📥 {self.in_topic}: lin={v:.3f}, ang={w:.3f} -> desired={want.name}")

    # ---- 메인 제어 루프 ----
    def control_loop(self):
        now = self.now_ms()

        # (0) 워치독: 입력 없으면 STOP
        if now - self.last_input_ms > WATCHDOG_MS:
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"WD STOP")
                self.current = Mode.STOP
            # 모든 보류 상태 취소
            self.pending_after_stop = None
            self.brake_until = 0
            return

        # (1) 브레이크 펄스 구간이면, 역방향 구동 유지
        if now < self.brake_until:
            # brake_mode가 None일 일은 없음 (방어)
            pins, label = pins_for_mode(self.brake_mode or Mode.STOP)
            if self.current != self.brake_mode:
                gpioset(*pins, f"BRAKE {label}")
                self.current = self.brake_mode
            return
        else:
            # 브레이크 끝났다면, 정지로 전환 (post-brake)
            if self.brake_until != 0:
                self.brake_until = 0
                self.brake_mode = None
                if self.current != Mode.STOP:
                    gpioset(0,0,0,0,"POST-BRAKE STOP")
                    self.current = Mode.STOP
                # 브레이크 이후에는 hold를 잠깐 줘 과도한 명령 방지
                self.hold_until = now + HOLD_MS
                return

        # (2) 회전 전/후 강제 STOP 구간
        if now < self.stop_until:
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"TURN-STOP HOLD")
                self.current = Mode.STOP
            return

        # (3) STOP 구간이 막 끝났고, 대기 중 전환이 있으면 적용
        if self.pending_after_stop is not None:
            next_mode = self.pending_after_stop
            pins, label = pins_for_mode(next_mode)
            gpioset(*pins, f"APPLY AFTER STOP → {label}")
            self.current = next_mode
            self.pending_after_stop = None
            self.hold_until = now + HOLD_MS
            return

        # (4) 일반 hold 시간 동안은 유지
        if now < self.hold_until:
            return

        # (5) 정/역 전환 데드타임 중이면 STOP 유지
        if now < self.rev_until:
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"REV-DEADTIME HOLD")
                self.current = Mode.STOP
            return

        # (6) 원하는 모드와 현재 모드를 비교하여 상태 전환 판단
        next_mode = self.desired

        # 같으면 아무 것도 안 함
        if next_mode == self.current:
            return

        # (6-a) 정↔역 전환 보호: STOP 후 데드타임
        if is_reverse_pair(self.current, next_mode):
            gpioset(0,0,0,0,"ENTER REV-DEADTIME")
            self.current = Mode.STOP
            self.rev_until = now + REVERSE_DEADTIME_MS
            self.hold_until = self.rev_until
            self.pending_after_stop = None
            return

        # (6-b) ★ 회전 전/후에는 반드시 STOP
        if is_drive(self.current) and is_turn(next_mode):
            # 드라이브 → 회전: 선 STOP
            self.pending_after_stop = next_mode
            self.stop_until = now + PRE_TURN_STOP_MS
            gpioset(0,0,0,0,"PRE-TURN STOP")
            self.current = Mode.STOP
            return

        if is_turn(self.current) and is_drive(next_mode):
            # 회전 → 드라이브: 선 STOP
            self.pending_after_stop = next_mode
            self.stop_until = now + POST_TURN_STOP_MS
            gpioset(0,0,0,0,"POST-TURN STOP")
            self.current = Mode.STOP
            return

        if is_turn_swap(self.current, next_mode):
            # 좌↔우 회전 전환도 짧게 STOP
            self.pending_after_stop = next_mode
            self.stop_until = now + TURN_SWAP_STOP_MS
            gpioset(0,0,0,0,"TURN↔TURN STOP")
            self.current = Mode.STOP
            return

        # (6-c) 원하는 모드가 STOP일 때: 브레이크(옵션) → STOP
        if next_mode == Mode.STOP:
            # 현재가 드라이브 중이면 짧게 역방향 브레이크
            if BRAKE_MS > 0 and is_drive(self.current):
                self.brake_mode = Mode.BWD if self.current == Mode.FWD else Mode.FWD
                self.brake_until = now + BRAKE_MS
                pins, label = pins_for_mode(self.brake_mode)
                gpioset(*pins, f"ENTER BRAKE {label} {BRAKE_MS}ms")
                # current는 brake_mode로 표시
                self.current = self.brake_mode
                return
            # 회전 중 STOP이거나 브레이크 사용 안 함 → 즉시 STOP
            if self.current != Mode.STOP:
                gpioset(0,0,0,0,"STOP")
                self.current = Mode.STOP
                self.hold_until = now + HOLD_MS
            return

        # (6-d) 위 케이스가 아니면 바로 적용 (drive→drive, turn→turn 등)
        pins, label = pins_for_mode(next_mode)
        gpioset(*pins, f"APPLY {label}")
        self.current = next_mode
        self.hold_until = now + HOLD_MS

    # ---- 안전 종료 처리 ----
    def destroy_node(self):
        """노드 파괴 시 모터 정지 보장"""
        try:
            gpioset(0,0,0,0,"ON DESTROY STOP")
        except Exception:
            pass
        super().destroy_node()

# ============ main ============
def main(args=None):
    rclpy.init(args=args)
    node = CmdVelInertiaComp()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("🔻 KeyboardInterrupt: stopping motors and shutting down")
    finally:
        # 안전 정지
        try:
            gpioset(0,0,0,0,"FINAL STOP")
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
