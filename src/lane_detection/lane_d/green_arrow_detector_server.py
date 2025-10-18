#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from msgs_lane.srv import ArrowDetection

class GreenArrowDetectorServer(Node):
    def __init__(self):
        super().__init__('green_arrow_detector_server')
        
        # 创建图像QoS配置
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 创建图像订阅器
        self.image_sub = self.create_subscription(
            Image,
            '/D435_camera/image_raw',
            self.image_callback,
            image_qos
        )
        
        # 创建服务
        self.srv = self.create_service(
            ArrowDetection,
            'arrowdetection',
            self.detect_arrow_callback
        )
        
        # 初始化CvBridge
        self.bridge = CvBridge()
        
        # 初始化方向状态
        self.current_direction = "未检测到箭头"
        self.current_angle = 0.0
        
        # 设置方向判断阈值
        self.left_threshold = -40  # 左转阈值
        self.right_threshold = 40  # 右转阈值
        
        self.get_logger().info('绿色箭头检测服务已启动')

    def get_direction_text(self, angle_deg):
        """根据角度判断方向"""
        angle_deg = angle_deg % 360
        if angle_deg > 180:
            angle_deg -= 360
            

        if angle_deg > 0:
            return "左转"  # 正角度接近180度时是左转
        else:
            return "右转"  # 负角度接近180度时是右转


    def detect_arrow_callback(self, request, response):
        """处理箭头检测服务请求"""
        # 直接返回当前检测结果
        response.direction = self.current_direction
        response.angle = float(self.current_angle)
        self.get_logger().info(f'检测到箭头: 方向={response.direction}, 角度={response.angle}')
        return response

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
            
            lower_green = np.array([35, 50, 50])
            upper_green = np.array([85, 255, 255])
            
            green_mask = cv2.inRange(hsv, lower_green, upper_green)
            
            kernel = np.ones((5,5), np.uint8)
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, kernel)
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, kernel)
            
            contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            self.current_direction = "未检测到箭头"
            self.current_angle = 0.0
            
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < 100:
                    continue
                
                hull = cv2.convexHull(contour)
                
                M = cv2.moments(contour)
                if M["m00"] != 0:
                    if len(hull) > 2:
                        max_dist = 0
                        far_points = None
                        for i in range(len(hull)):
                            for j in range(i+1, len(hull)):
                                dist = cv2.norm(hull[i] - hull[j])
                                if dist > max_dist:
                                    max_dist = dist
                                    far_points = (hull[i][0], hull[j][0])
                        
                        if far_points is not None:
                            direction = far_points[1] - far_points[0]
                            angle = np.arctan2(direction[1], direction[0])
                            angle_deg = np.degrees(angle)
                            
                            self.current_angle = angle_deg
                            self.current_direction = self.get_direction_text(angle_deg)
            
        except Exception as e:
            self.get_logger().error(f'图像处理错误: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = GreenArrowDetectorServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()