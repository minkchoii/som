#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from geometry_msgs.msg import TransformStamped
import tf2_ros
import math
import time
import subprocess

# --- GPIO 설정 ---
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
        print(f"모터 명령: {label}")
    except subprocess.CalledProcessError as e:
        print(f"GPIO 설정 실패: {e}")
    except FileNotFoundError:
        print(f"'{GPIOSET_PATH}' 명령을 찾을 수 없습니다.")

class SmartLidarDriver(Node):
    def __init__(self):
        super().__init__('smart_lidar_driver')

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_goal = None
        self.current_command = 'S'

        self.segment_size = 320
        self.threshold = 1.2

        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(Path, '/plan', self.plan_callback, 10)
        self.create_timer(0.05, self.send_command)

        self.get_logger().info("보정 주행 포함 LaserScan Driver 시작됨")

    def get_angle_threshold_by_distance(self, distance):
    # 거리 0.5m 이하면 5도, 1m면 10도, 2m 이상이면 최대 25도까지
        return min(max(5, distance * 10), 25)

    def adaptive_angle_threshold(self, distance, theta_min=5.0, theta_max=30.0, K=10.0, alpha=0.5):
        """
        거리 distance에 기반하여 방향 허용 오차 각도를 계산.
        가까울수록 작은 허용치, 멀수록 커지지만 theta_max 이상 안됨.
        """
        thr = theta_min + K * (distance ** alpha)
        if thr > theta_max:
            thr = theta_max
        return thr

    def plan_callback(self, msg: Path):
        if msg.poses:
            goal_pose = msg.poses[-1].pose.position
            self.latest_goal = goal_pose
            self.get_logger().info(
                f"목표 위치 저장: ({goal_pose.x:.2f}, {goal_pose.y:.2f})")

    def scan_callback(self, msg: LaserScan):
        # 좌/우 라이다 구간만 추출
        left = msg.ranges[0:self.segment_size]
        right = msg.ranges[len(msg.ranges) - self.segment_size:]

        left_cnt = len([r for r in left if msg.range_min < r < self.threshold])
        right_cnt = len([r for r in right if msg.range_min < r < self.threshold])

        if left_cnt == 0 and right_cnt == 0:
            self.current_command = self.get_angle_based_command()
        elif right_cnt >= left_cnt:
            self.current_command = 'L'
        else:
            self.current_command = 'R'

    # 기존 get_angle_based_command 함수 수정
    def get_angle_based_command(self):
        if self.latest_goal is None:
            return 'S'

        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # 현재 위치 + 방향
            current = trans.transform.translation
            q = trans.transform.rotation
            yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)
            yaw_forward = self.normalize_angle(yaw + math.pi)
            yaw_deg = math.degrees(yaw_forward)

            # 목표 방향
            dx = self.latest_goal.x - current.x
            dy = self.latest_goal.y - current.y
            yaw_target = math.atan2(dy, dx)
            yaw_target_deg = math.degrees(yaw_target)

            # 거리 계산
            distance = math.sqrt(dx ** 2 + dy ** 2)
            delta_deg = self.normalize_angle_deg(yaw_target_deg - yaw_deg)

            # 거리 기반 허용 각도 계산
            angle_threshold = self.get_angle_threshold_by_distance(distance)

            # angle_threshold = self.adaptive_angle_threshold(distance)

            print(f"거리: {distance:.2f} m, 방향 오차: {delta_deg:.2f}°, 허용 각도: {angle_threshold:.2f}°")

            # 명령 판단
            if distance <= 1.4:
                return 'CS'
            elif abs(delta_deg) <= angle_threshold:
                return 'F'
            elif delta_deg > 0:
                return 'L'
            else:
                return 'R'


        except Exception as e:
            self.get_logger().warn(f"TF 조회 실패: {str(e)}")
            return 'F'


    def send_command(self):
        cmd = self.current_command.strip()
        if cmd == 'F':
            set_motor_state(1, 0, 1, 0, label="직진")
        elif cmd == 'L':
            set_motor_state(0, 1, 1, 0, label="좌회전")
        elif cmd == 'R':
            set_motor_state(1, 0, 0, 1, label="우회전")
        elif cmd == 'S':
            set_motor_state(0, 0, 0, 0, label="정지")
        elif cmd == 'CS':
            set_motor_state(0, 1, 0, 1, label="후진")
            time.sleep(0.3)
            set_motor_state(0, 0, 0, 0, label="정지")
            time.sleep(20)

    def quaternion_to_yaw(self, x, y, z, w):
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

    def normalize_angle(self, angle_rad):
        return (angle_rad + math.pi) % (2 * math.pi) - math.pi

    def normalize_angle_deg(self, angle_deg):
        return (angle_deg + 180) % 360 - 180

def main(args=None):
    rclpy.init(args=args)
    node = SmartLidarDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("종료됨 (Ctrl+C)")
    finally:
        set_motor_state(0, 0, 0, 0, label="종료 정지")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
