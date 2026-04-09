#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from math import atan2, asin, degrees

class SimpleOdomListener(Node):
    def __init__(self):
        super().__init__('simple_odom_listener')
        self.subscription = self.create_subscription(
            Odometry,
            '/mi_desktop_48_b0_2d_7b_02_ee/odom_out',
            self.odom_callback,
            10
        )

    def odom_callback(self, msg):
        # 获取位置
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # 四元数转 yaw
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w

        # 欧拉角计算 (仅 yaw，绕 z 轴旋转)
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = atan2(siny_cosp, cosy_cosp)
        yaw_deg = degrees(yaw)

        self.get_logger().info(
            f"Position -> x: {x:.2f}, y: {y:.2f}, Yaw: {yaw_deg:.1f}°"
        )

def main(args=None):
    rclpy.init(args=args)
    node = SimpleOdomListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
