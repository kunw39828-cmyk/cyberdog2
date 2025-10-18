# lane_detection/set_initial_pose.py
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
import time

class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__('set_initial_pose')
        self.publisher = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        timer_period = 2.0
        self.timer = self.create_timer(timer_period, self.publish_initial_pose)

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = -2.44
        msg.pose.pose.position.y = 0.81
        msg.pose.pose.orientation.z = 0.722342
        msg.pose.pose.orientation.w = 0.691536
        msg.pose.covariance[0] = 0.25  # x
        msg.pose.covariance[7] = 0.25  # y
        msg.pose.covariance[35] = 0.06853892326654787  # yaw
        self.publisher.publish(msg)
        self.get_logger().info("Initial pose published.")
        self.destroy_timer(self.timer)  # 一次性发送后销毁定时器

def main(args=None):
    rclpy.init(args=args)
    node = InitialPosePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
