import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from msgs_lane.srv import Qrcode
import cv2
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
import ament_index_python
import os
import time
from rclpy.executors import MultiThreadedExecutor

class ImageService(Node):
    def __init__(self):
        super().__init__('image_service_node')
        # 创建服务
        self.srv = self.create_service(
            Qrcode, 
            'Qrcode', 
            self.image_callback
        )
        # 创建订阅者，但不持续打印，只用于获取最新一帧
        self.latest_image = None
        self.sub = self.create_subscription(
            Image,
            '/image_rgb',
            self.image_callback,
            qos_profile=rclpy.qos.QoSProfile(depth=1)
        )
        self.get_logger().info("Image service ready.")

    def image_callback(self, msg):
        self.latest_image = msg  # 保存最新一帧
        print("Got image!")

    def handle_get_image(self, request, response):
        if self.latest_image is not None:
            response.success = True
            response.message = "Got latest image!"
        else:
            response.success = False
            response.message = "No image received yet."
        return response

def main(args=None):
    rclpy.init(args=args)
    node = ImageService()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == "__main__":
    main()
