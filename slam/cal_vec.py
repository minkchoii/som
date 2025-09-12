#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import TransformStamped
import tf2_ros
import numpy as np

class GoalVectorCalculator(Node):
    def __init__(self):
        super().__init__('goal_vector_calculator')

        # TF Buffer 초기화
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # /plan 구독
        self.create_subscription(Path, '/plan', self.plan_callback, 10)

        # 10Hz로 주기적 벡터 계산 타이머
        self.create_timer(0.1, self.compute_vector)

        # 최종 목적지 저장용 변수
        self.latest_goal = None

        self.get_logger().info("🚀 목표 벡터 계산기 시작됨")

    def plan_callback(self, msg: Path):
        if msg.poses:
            goal_pose = msg.poses[-1].pose.position
            self.latest_goal = goal_pose
            self.get_logger().info(
                f"🎯 최초 목적지 설정: ({goal_pose.x:.2f}, {goal_pose.y:.2f})")

    def compute_vector(self):
        if self.latest_goal is None:
            # 아직 목적지 설정이 안 되었으면 패스
            return

        try:
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            current = trans.transform.translation
            current_x = current.x
            current_y = current.y

            # 벡터 계산
            dx = self.latest_goal.x - current_x
            dy = self.latest_goal.y - current_y
            vec = np.array([dx, dy])

            distance = np.linalg.norm(vec)
            direction_rad = np.arctan2(dy, dx)
            direction_deg = np.degrees(direction_rad)

            self.get_logger().info(
                f"📍 현재위치: ({current_x:.2f}, {current_y:.2f}) → 🎯 목표까지 벡터: ({dx:.2f}, {dy:.2f}) | 거리: {distance:.2f} m | 방향: {direction_deg:.2f}°")

        except Exception as e:
            self.get_logger().warn(f"❌ 현재 위치 조회 실패: {str(e)}")

def main(args=None):
    rclpy.init(args=args)
    node = GoalVectorCalculator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
