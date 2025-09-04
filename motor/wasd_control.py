#!/usr/bin/env python3
import curses, serial, time, os

PORT = os.environ.get("ARDUINO_PORT", "/dev/ttyACM1")
BAUD = 9600

MOVE_KEYS = {ord('w'): b'w', ord('a'): b'a', ord('s'): b's', ord('d'): b'd'}
SPEED_UP_KEYS = (ord('+'), ord('='))
SPEED_DOWN_KEY = ord('-')
STOP_KEY = ord(' ')   # 스페이스로 즉시 정지
QUIT_KEYS = (ord('q'), 27)  # q 또는 ESC

# 타이밍 설정
GRACE_MS = 300   # 첫 입력 후 키반복이 시작될 때까지 허용 (OS 키반복 지연 보정)
RELEASE_MS = 90  # 키반복이 끊기면 이 시간 내에 즉시 정지

def main(stdscr):
    stdscr.nodelay(True)
    stdscr.keypad(True)
    curses.cbreak()
    curses.noecho()
    stdscr.addstr(0, 0, "W/A/S/D move | Space=STOP | +/- speed | q=quit")
    stdscr.refresh()

    ser = serial.Serial(PORT, BAUD, timeout=0.05)
    time.sleep(2.0)  # 아두이노 리셋 대기

    speed = 255  # 0~255 가정
    ser.write(f'v{speed}\n'.encode())

    current_move = None          # 현재 누르고 있는 이동키 (ord)
    first_down_time = 0.0        # 해당 키를 처음 누른 시간
    last_repeat_time = 0.0       # 마지막으로 같은 키 입력이 들어온 시간

    try:
        while True:
            ch = stdscr.getch()
            now = time.time() * 1000.0  # ms 단위

            if ch == -1:
                # 입력이 없을 때: 현재 이동키가 있고, GRACE 이후 반복이 끊겼으면 즉시 정지
                if current_move is not None:
                    # GRACE 기간 지나고, 반복이 끊긴 지 RELEASE_MS 초과 → 손 뗀 것으로 판단
                    if (now - first_down_time) > GRACE_MS and (now - last_repeat_time) > RELEASE_MS:
                        ser.write(b'x')
                        current_move = None
                time.sleep(0.01)
                continue

            # 종료
            if ch in QUIT_KEYS:
                ser.write(b'x')
                break

            # 즉시 정지(스페이스)
            if ch == STOP_KEY:
                ser.write(b'x')
                current_move = None
                first_down_time = 0
                last_repeat_time = 0
                continue

            # 속도 조절
            if ch in SPEED_UP_KEYS:
                speed = min(255, speed + 15)
                ser.write(f'v{speed}\n'.encode())
            elif ch == SPEED_DOWN_KEY:
                speed = max(0, speed - 15)
                ser.write(f'v{speed}\n'.encode())

            # 이동키 처리
            if ch in MOVE_KEYS:
                # 같은 방향키가 반복으로 들어오는 경우 갱신만
                if current_move == ch:
                    last_repeat_time = now
                else:
                    # 다른 키로 전환: 이전 이동을 즉시 멈추고 새 키로 이동 시작(더 민첩한 조작감)
                    if current_move is not None:
                        ser.write(b'x')
                    current_move = ch
                    first_down_time = now
                    last_repeat_time = now
                    ser.write(MOVE_KEYS[ch])

            # 화면 표시
            view_key = chr(ch) if 32 <= ch < 127 else str(ch)
            stdscr.addstr(2, 0, f"Last key: {view_key:<3} | Speed: {speed:<3} | Holding: {chr(current_move) if current_move else '-'}     ")
            stdscr.clrtoeol()
            stdscr.refresh()

    except KeyboardInterrupt:
        ser.write(b'x')
    finally:
        ser.write(b'x')
        ser.close()

if __name__ == "__main__":
    curses.wrapper(main)
