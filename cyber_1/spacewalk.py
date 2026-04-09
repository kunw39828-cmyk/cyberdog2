#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from cyberdog_interfaces.srv import JointCommand, Motion

class RedDetector(Node):
    def __init__(self):
        super().__init__('red_detector_spacewalk')

        # ROS2 话题订阅
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image, '/camera/color/image_raw', self.image_callback, 10)

        # CyberDog 控制接口
        self.joint_client = self.create_client(JointCommand, '/cyberdog/joint_cmd')
        self.motion_client = self.create_client(Motion, '/cyberdog/motion_cmd')

        self.wait_for_service(self.joint_client, "joint_cmd")
        self.wait_for_service(self.motion_client, "motion_cmd")

        self.detected_red = False  # 是否检测到红色
        self.timer_active = False  # 是否进入太空步计时

    def wait_for_service(self, client, name):
        while not client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"等待服务 {name} ...")

    def image_callback(self, msg):
        """处理摄像头图像，检测红色区域"""
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 红色范围 (两个区间)
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])

        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        red_area = cv2.countNonZero(mask)

        if red_area > 5000 and not self.detected_red:  # 阈值：检测到大块红色
            self.detected_red = True
            self.get_logger().info("检测到红色限高杆，开始下蹲+太空步")
            self.lower_knees()
            self.start_spacewalk(duration=10)  # 太空步持续 10 秒

    def lower_knees(self):
        """降低膝关节"""
        req = JointCommand.Request()
        req.joint_names = ["lf_knee", "rf_knee", "lh_knee", "rh_knee"]
        req.positions = [-0.6, -0.6, -0.6, -0.6]
        req.velocities = [0.5, 0.5, 0.5, 0.5]
        self.joint_client.call_async(req)
        self.get_logger().info("膝盖下蹲完成")

    def start_spacewalk(self, duration=10):
        """进入太空步，并维持一段时间"""
        if self.timer_active:
            return
        self.timer_active = True

        # 启动太空步
        req = Motion.Request()
        req.mode = Motion.Request.MODE_WALK
        req.velocity = 0.05
        req.step_height = 0.02
        req.step_frequency = 0.5
        self.motion_client.call_async(req)
        self.get_logger().info("进入太空步模式")

        # 定时退出
        self.create_timer(duration, self.stop_spacewalk)

    def stop_spacewalk(self):
        """退出太空步，恢复正常步态"""
        req = Motion.Request()
        req.mode = Motion.Request.MODE_WALK
        req.velocity = 0.2
        req.step_height = 0.05
        req.step_frequency = 1.0
        self.motion_client.call_async(req)

        self.get_logger().info("太空步结束，恢复正常行走")
        self.timer_active = False

def main(args=None):
    rclpy.init(args=args)
    node = RedDetector()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
