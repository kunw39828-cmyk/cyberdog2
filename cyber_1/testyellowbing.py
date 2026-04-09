#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from std_srvs.srv import SetBool

class UpperYellowDetector(Node):
    def __init__(self):
        super().__init__('upper_yellow_detector')
        
        # 创建图像订阅器
        self.image_sub = self.create_subscription(
            Image,
            '/image_rgb',
            self.image_callback,
            QoSProfile(depth=1)
        )
        
        # 创建服务
        self.srv = self.create_service(
            SetBool,
            'check_yellow_region',
            self.check_yellow_callback
        )
        
        # 初始化CvBridge
        self.bridge = CvBridge()
        
        # 存储检测结果
        self.has_yellow = False
        self.yellow_area = 0.0
        self.max_yellow_area = 0.0
        self.latest_result_image = None
        
        # 参数设置
        self.yellow_area_threshold = 3000  # 黄色区域面积阈值
        self.upper_ratio = 0.5  # 图像上半部分的比例
        
        # 调试显示
        self.debug = True
        self.get_logger().info('图像上半部分黄色区域检测服务已启动')

    def check_yellow_callback(self, request, response):
        """处理黄色区域检测服务请求"""
        response.success = self.has_yellow
        response.message = f"检测到黄色区域: {self.has_yellow}, 面积: {self.max_yellow_area}"
        return response

    def image_callback(self, msg):
    
        current_time = self.get_clock().now().to_msg().sec
        try:
            # 转换图像格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 处理图像并检测黄色区域
            self.process_image(cv_image)
            

            self.display_results(cv_image)
            
        except Exception as e:
            self.get_logger().error(f'图像处理错误: {str(e)}')

    def process_image(self, cv_image):
        """处理图像并检测黄色区域"""
        # 重置检测状态
        self.has_yellow = False
        self.max_yellow_area = 0.0
        
        # 获取图像尺寸
        height, width = cv_image.shape[:2]
        
        # 定义上半部分区域 (只处理上半部分)
        upper_height = int(height * self.upper_ratio)
        roi = cv_image[0:upper_height, 0:width]
        
        # 检测黄色区域
        yellow_mask = self.detect_yellow_regions(roi)
        
        # 查找轮廓
        contours, _ = cv2.findContours(yellow_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if contours:
            # 找到最大面积的轮廓
            max_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(max_contour)
            self.max_yellow_area = area
            
            # 检查是否超过阈值
            self.has_yellow = area > self.yellow_area_threshold
            
            # 在原始图像上绘制结果
            cv2.drawContours(roi, [max_contour], -1, (0, 255, 255), 2)
            
            # 添加文本信息
            status = "YELLOW DETECTED" if self.has_yellow else "Yellow (small)"
            cv2.putText(roi, f"{status}: {int(area)}", 
                       (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            
            # 绘制ROI边界
            cv2.line(cv_image, (0, upper_height), (width, upper_height), (0, 0, 255), 2)
            cv2.putText(cv_image, "UPPER REGION", (10, upper_height - 10), 
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
            
            # 存储结果图像用于显示
            self.latest_result_image = cv_image.copy()

    def detect_yellow_regions(self, image):
        """检测黄色区域并返回掩膜"""
        # 转换到HSV颜色空间
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # 定义黄色HSV范围 (根据实际场景调整)
        lower_yellow = np.array([20, 100, 100])
        upper_yellow = np.array([30, 255, 255])
        
        # 创建黄色掩膜
        mask = cv2.inRange(hsv, lower_yellow, upper_yellow)
        
        # 形态学操作优化
        kernel_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close)
        
        return mask

    def display_results(self, cv_image):
        """显示处理结果"""
        if self.latest_result_image is not None:
            # 显示原始图像和处理结果
            cv2.imshow("Yellow Region Detection", self.latest_result_image)
            cv2.waitKey(1)
        else:
            # 显示原始图像（无结果时）
            cv2.imshow("Yellow Region Detection", cv_image)
            cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = UpperYellowDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()