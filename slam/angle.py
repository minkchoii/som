#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import TransformStamped
import tf2_ros
import math

class HeadingComparator(Node):
    def __init__(self):
        super().__init__('heading_comparator')

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # plan 구독
        self.latest_goal = None
        self.create_subscription(Path, '/plan', self.plan_callback, 10)

        # 10Hz 주기로 방향 계산 실행
        self.create_timer(0.1, self.compare_headings)

        self.get_logger().info("보트 현재 각도 vs 목표 각도 계산기 시작됨")

    def plan_callback(self, msg: Path):
        if msg.poses:
            goal_pose = msg.poses[-1].pose.position
            self.latest_goal = goal_pose
            self.get_logger().info(
                f"목표 위치 저장됨: ({goal_pose.x:.2f}, {goal_pose.y:.2f})")
            
    def compare_headings(self):
        if self.latest_goal is None:
            return

        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # 현재 위치
            current = trans.transform.translation
            current_x = current.x
            current_y = current.y

            # 쿼터니언 → Yaw
            q = trans.transform.rotation
            yaw_current = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)

            # 🔁 180도 반전 (보트는 -X가 전방)
            yaw_forward = self.normalize_angle(yaw_current + math.pi)
            yaw_current_deg = math.degrees(yaw_forward)

            # 목표 방향
            dx = self.latest_goal.x - current_x
            dy = self.latest_goal.y - current_y
            yaw_target = math.atan2(dy, dx)
            yaw_target_deg = math.degrees(yaw_target)

            self.get_logger().info(
                f"현재방향: {yaw_current_deg:.2f}°, 목표방향: {yaw_target_deg:.2f}°")

        except Exception as e:
            self.get_logger().warn(f"TF 조회 실패: {str(e)}")

    def normalize_angle(self, angle_rad):
        return (angle_rad + math.pi) % (2 * math.pi) - math.pi


    def quaternion_to_yaw(self, x, y, z, w):
        """쿼터니언 → Yaw (Z축 회전) 변환 함수"""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

def main(args=None):
    rclpy.init(args=args)
    node = HeadingComparator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("종료됨 (Ctrl+C)")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
