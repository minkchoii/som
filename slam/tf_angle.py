#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
import tf2_ros
import math

class HeadingPrinter(Node):
    def __init__(self):
        super().__init__('heading_printer')

        # TF buffer + listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.get_logger().info("🚤 보트 방향각(Yaw) 출력 노드 시작됨")

        # 주기적으로 방향 각도 출력 (10Hz)
        self.create_timer(0.1, self.print_heading)

    def print_heading(self):
        try:
            # map → base_link 변환 받기
            trans: TransformStamped = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1)
            )

            # 쿼터니언 → yaw 변환
            q = trans.transform.rotation
            yaw = self.quaternion_to_yaw(q.x, q.y, q.z, q.w)
            yaw_deg = math.degrees(yaw)

            self.get_logger().info(f"🧭 현재 보트 방향 각도: {yaw_deg:.2f}°")

        except Exception as e:
            self.get_logger().warn(f"❌ TF 조회 실패: {str(e)}")

    def quaternion_to_yaw(self, x, y, z, w):
        """쿼터니언 → Yaw (Z축 회전) 변환 함수"""
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        return math.atan2(siny_cosp, cosy_cosp)

def main(args=None):
    rclpy.init(args=args)
    node = HeadingPrinter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("🛑 종료됨 (Ctrl+C)")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
