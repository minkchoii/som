#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import RPi.GPIO as GPIO # gpioset 대신 RPi.GPIO 라이브러리 사용

# --- GPIO 핀 설정 (BCM 모드 기준) ---
MOTOR_A_FRONT = 19
MOTOR_A_BACK  = 26
MOTOR_B_FRONT = 21
MOTOR_B_BACK  = 20
DEAD_ZONE = 0.1

# --- PWM 객체를 저장할 글로벌 변수 ---
pwm_a = None
pwm_b = None

def setup_gpio():
    """GPIO 핀을 설정하고 PWM을 시작하는 함수"""
    global pwm_a, pwm_b
    GPIO.setmode(GPIO.BCM)
    GPIO.setwarnings(False)
    
    # 모든 모터 핀을 출력으로 설정하고 초기 상태는 LOW(꺼짐)로 지정
    pins = [MOTOR_A_FRONT, MOTOR_A_BACK, MOTOR_B_FRONT, MOTOR_B_BACK]
    GPIO.setup(pins, GPIO.OUT, initial=GPIO.LOW)

    # 전진 핀에 PWM 객체 생성 (주파수 100Hz)
    pwm_a = GPIO.PWM(MOTOR_A_FRONT, 100)
    pwm_b = GPIO.PWM(MOTOR_B_FRONT, 100)
    
    # PWM 시작 (초기 속도 0)
    pwm_a.start(0)
    pwm_b.start(0)

def set_motor_state(state, speed_duty_cycle=0):
    """지정된 상태와 속도(Duty Cycle)에 따라 모터를 제어하는 함수"""
    if state == "forward":
        pwm_a.ChangeDutyCycle(speed_duty_cycle)
        GPIO.output(MOTOR_A_BACK, GPIO.LOW)
        pwm_b.ChangeDutyCycle(speed_duty_cycle)
        GPIO.output(MOTOR_B_BACK, GPIO.LOW)
    elif state == "backward":
        # 후진은 PWM 제어 없이 최대 속도로만 구현 (필요시 수정 가능)
        pwm_a.ChangeDutyCycle(0)
        GPIO.output(MOTOR_A_BACK, GPIO.HIGH)
        pwm_b.ChangeDutyCycle(0)
        GPIO.output(MOTOR_B_BACK, GPIO.HIGH)
    elif state == "left_turn": # 제자리 좌회전
        pwm_a.ChangeDutyCycle(0)
        GPIO.output(MOTOR_A_BACK, GPIO.HIGH) # A모터(왼쪽) 후진
        pwm_b.ChangeDutyCycle(speed_duty_cycle)
        GPIO.output(MOTOR_B_BACK, GPIO.LOW) # B모터(오른쪽) 전진
    elif state == "right_turn": # 제자리 우회전
        pwm_a.ChangeDutyCycle(speed_duty_cycle)
        GPIO.output(MOTOR_A_BACK, GPIO.LOW) # A모터(왼쪽) 전진
        pwm_b.ChangeDutyCycle(0)
        GPIO.output(MOTOR_B_BACK, GPIO.HIGH) # B모터(오른쪽) 후진
    elif state == "braking": # 역추진 제동
        pwm_a.ChangeDutyCycle(0)
        GPIO.output(MOTOR_A_BACK, GPIO.HIGH)
        pwm_b.ChangeDutyCycle(0)
        GPIO.output(MOTOR_B_BACK, GPIO.HIGH)
    else: # "stop"
        pwm_a.ChangeDutyCycle(0)
        GPIO.output(MOTOR_A_BACK, GPIO.LOW)
        pwm_b.ChangeDutyCycle(0)
        GPIO.output(MOTOR_B_BACK, GPIO.LOW)

class CmdVelToGpio(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_gpio_controller')

        # ⭐️ 속도 설정: 150/255 비율을 0~100 사이의 Duty Cycle 값으로 변환
        self.speed_duty_cycle = (150 / 255.0) * 100 

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_smoothed',
            self.listener_callback,
            10)
        
        # ⚙️ 상태(State) 변수 정의 (기존과 동일)
        self.STATE_NORMAL = "NORMAL"
        self.STATE_BRAKING = "BRAKING"
        self.STATE_POST_BRAKE_TURN = "POST_BRAKE_TURN"
        self.current_state = self.STATE_NORMAL

        # ⚙️ 타이머 관련 변수 초기화 (기존과 동일)
        self.brake_start_time = 0.0
        self.BRAKE_DURATION = 0.4

        # ⚙️ 최신 Twist 메시지를 저장할 변수 (기존과 동일)
        self.latest_twist_msg = Twist()

        # ⚙️ 0.05초 주기로 timer_callback 함수를 실행하는 타이머 생성 (기존과 동일)
        self.timer = self.create_timer(0.05, self.timer_callback)
        
        self.get_logger().info("✅ /cmd_vel_smoothed 구독 및 상태 머신 준비 완료 (PWM 적용)")
        set_motor_state("stop")

    def listener_callback(self, msg: Twist):
        # 이 함수의 로직은 기존과 완전히 동일합니다.
        is_currently_moving_forward = self.latest_twist_msg.linear.x > DEAD_ZONE
        is_new_cmd_turning = abs(msg.angular.z) > DEAD_ZONE
        is_new_cmd_forward = msg.linear.x > DEAD_ZONE

        if self.current_state == self.STATE_NORMAL and is_currently_moving_forward and is_new_cmd_turning and is_new_cmd_forward:
            self.get_logger().info(f"🚢 고속 회전 감지! 상태를 '{self.STATE_BRAKING}'으로 변경합니다.")
            self.current_state = self.STATE_BRAKING
            self.brake_start_time = self.get_clock().now().nanoseconds / 1e9
        
        self.latest_twist_msg = msg

    def timer_callback(self):
        # 이 함수의 로직은 기존과 동일하되, 모터 제어 함수 호출 방식만 변경됩니다.
        if self.current_state == self.STATE_BRAKING:
            set_motor_state("braking") # 역추진 제동
            current_time = self.get_clock().now().nanoseconds / 1e9
            
            if current_time - self.brake_start_time >= self.BRAKE_DURATION:
                self.get_logger().info(f"🛑 제동 완료! 상태를 '{self.STATE_POST_BRAKE_TURN}'으로 변경합니다.")
                self.current_state = self.STATE_POST_BRAKE_TURN

        elif self.current_state == self.STATE_POST_BRAKE_TURN:
            angular_z = self.latest_twist_msg.angular.z
            if angular_z > DEAD_ZONE: # 좌회전
                set_motor_state("left_turn", self.speed_duty_cycle)
            elif angular_z < -DEAD_ZONE: # 우회전
                set_motor_state("right_turn", self.speed_duty_cycle)
            
            if abs(angular_z) < DEAD_ZONE:
                self.get_logger().info(f"🚦 회전 종료. 상태를 '{self.STATE_NORMAL}'으로 복귀합니다.")
                self.current_state = self.STATE_NORMAL

        elif self.current_state == self.STATE_NORMAL:
            linear_x = self.latest_twist_msg.linear.x
            angular_z = self.latest_twist_msg.angular.z
            
            if linear_x > DEAD_ZONE and abs(angular_z) < DEAD_ZONE:
                set_motor_state("forward", self.speed_duty_cycle)
            elif linear_x < -DEAD_ZONE:
                set_motor_state("backward")
            elif angular_z > DEAD_ZONE:
                set_motor_state("left_turn", self.speed_duty_cycle)
            elif angular_z < -DEAD_ZONE:
                set_motor_state("right_turn", self.speed_duty_cycle)
            else:
                set_motor_state("stop")

def main(args=None):
    # GPIO 초기 설정
    setup_gpio()
    
    rclpy.init(args=args)
    node = CmdVelToGpio()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('🛑 키보드 인터럽트로 노드를 종료합니다.')
    finally:
        node.get_logger().info('🔌 모터를 정지하고 노드를 종료합니다.')
        set_motor_state("stop")
        GPIO.cleanup() # GPIO 리소스 정리
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
