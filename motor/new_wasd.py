#!/usr/bin/env python3
import curses
import subprocess
import time
import sys
import os

# --- GPIO 설정 ---
GPIOSET_PATH = '/usr/bin/gpioset'
CHIP = 'gpiochip4'

# BCM 핀 번호 정의
motor_a_front_pin = 19  # A 모터 전진
motor_a_back_pin = 26   # A 모터 후진
motor_b_front_pin = 21  # B 모터 전진
motor_b_back_pin = 20   # B 모터 후진

# --- 키 설정 ---
MOVE_KEYS = {
    ord('w'): 'forward',
    ord('s'): 'backward',
    ord('a'): 'left',
    ord('d'): 'right'
}
STOP_KEY = ord(' ')      # 스페이스바로 즉시 정지
QUIT_KEYS = (ord('q'), 27) # q 또는 ESC로 종료

# --- 타이밍 설정 ---
GRACE_MS = 300   # 첫 입력 후 키반복이 시작될 때까지 허용 (OS 키반복 지연 보정)
RELEASE_MS = 90  # 키반복이 끊기면 이 시간 내에 즉시 정지

def set_motor_state(state: str):
    """지정된 상태에 따라 gpioset 명령을 실행하여 모터를 제어합니다."""
    a_f, a_b, b_f, b_b = 0, 0, 0, 0 # 기본 정지 상태

    if state == 'forward':
        a_f, b_f = 1, 1
    elif state == 'backward':
        a_b, b_b = 1, 1
    elif state == 'left':
        a_b, b_f = 1, 1
    elif state == 'right':
        a_f, b_b = 1, 1
    
    try:
        pin_args = [
            f"{motor_a_front_pin}={a_f}", f"{motor_a_back_pin}={a_b}",
            f"{motor_b_front_pin}={b_f}", f"{motor_b_back_pin}={b_b}",
        ]
        command = [GPIOSET_PATH, CHIP] + pin_args
        subprocess.run(command, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as e:
        curses.endwin()
        print(f"GPIO 제어 중 오류 발생: {e}", file=sys.stderr)
        print("스크립트를 'sudo'로 실행했는지 확인하세요.", file=sys.stderr)
        sys.exit(1)

def main(stdscr):
    stdscr.nodelay(True)
    stdscr.keypad(True)
    curses.cbreak()
    curses.noecho()
    stdscr.addstr(0, 0, "W/A/S/D: Move | Space: STOP | Q/ESC: Quit")
    stdscr.refresh()

    current_move_key = None      # 현재 누르고 있는 이동키 (ord)
    first_down_time = 0.0      # 해당 키를 처음 누른 시간
    last_repeat_time = 0.0     # 마지막으로 같은 키 입력이 들어온 시간

    try:
        while True:
            ch = stdscr.getch()
            now = time.time() * 1000.0  # ms 단위

            if ch == -1:
                # 입력이 없을 때: 현재 이동키가 있고, GRACE 이후 반복이 끊겼으면 즉시 정지
                if current_move_key is not None:
                    # GRACE 기간 지나고, 반복이 끊긴 지 RELEASE_MS 초과 → 손 뗀 것으로 판단
                    if (now - first_down_time) > GRACE_MS and (now - last_repeat_time) > RELEASE_MS:
                        set_motor_state('stop')
                        current_move_key = None
                time.sleep(0.01)
                continue

            if ch in QUIT_KEYS:
                break

            if ch == STOP_KEY:
                set_motor_state('stop')
                current_move_key = None
                continue

            if ch in MOVE_KEYS:
                # 같은 방향키가 반복으로 들어오는 경우 갱신만
                if current_move_key == ch:
                    last_repeat_time = now
                else:
                    # 다른 키로 전환: 이전 이동을 멈추고 새 키로 이동 시작
                    current_move_key = ch
                    first_down_time = now
                    last_repeat_time = now
                    set_motor_state(MOVE_KEYS[ch])

            # 화면 표시
            status = MOVE_KEYS.get(current_move_key, 'STOP').upper()
            stdscr.addstr(2, 0, f"Status: {status}")
            stdscr.clrtoeol()
            stdscr.refresh()

    finally:
        set_motor_state('stop')

if __name__ == "__main__":
    # if os.geteuid() != 0:
    #     print("이 스크립트는 GPIO 제어를 위해 루트 권한이 필요합니다.", file=sys.stderr)
    #     print("sudo python3 wasd_control.py'와 같이 실행해주세요.", file=sys.stderr)
    #     sys.exit(1)
    
    curses.wrapper(main)

