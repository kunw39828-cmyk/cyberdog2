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
        

        
        # 创建图像订阅器
        self.image_sub = self.create_subscription(
            Image,
            '/image_rgb',
            self.image_callback,
            qos_profile=rclpy.qos.QoSProfile(depth=1)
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
        
        # 设置凸性缺陷深度阈值
        self.defect_threshold = 20  # 凸性缺陷深度阈值（像素）
        
        # 设置箭头方向判断阈值
        self.direction_threshold = 0.1  # 方向判断阈值（向量比值）
        
        self.get_logger().info('绿色箭头检测服务已启动')

    def detect_arrow_callback(self, request, response):
        """处理箭头检测服务请求"""
        response.direction = self.current_direction
        response.angle = float(self.current_angle)
        return response

    def image_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
            
            # 优化HSV范围，更精确地识别绿色
            lower_green = np.array([40, 80, 80])
            upper_green = np.array([80, 255, 255])
            
            green_mask = cv2.inRange(hsv, lower_green, upper_green)
            
            # 形态学操作优化
            kernel_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3,3))
            kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (7,7))
            
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, kernel_open)
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, kernel_close)
            
            contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            self.current_direction = "未检测到箭头"
            self.current_angle = 0.0
            arrow_detected = False
            
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < 300:  # 增加面积阈值，过滤小区域
                    continue
                
                # 计算凸包
                hull = cv2.convexHull(contour, returnPoints=False)
                
                # 确保凸包有足够点计算凸性缺陷
                if len(hull) > 3:
                    # 计算凸性缺陷
                    defects = cv2.convexityDefects(contour, hull)
                    
                    if defects is not None:
                        # 寻找最大的凸性缺陷（箭头尖端）
                        max_defect = None
                        max_depth = 0
                        
                        for i in range(defects.shape[0]):
                            s, e, f, d = defects[i, 0]
                            if d > max_depth:
                                max_depth = d
                                max_defect = (s, e, f, d)
                        
                        # 检查是否找到有效的凸性缺陷
                        if max_defect is not None and max_depth > self.defect_threshold * 256:
                            s_idx, e_idx, f_idx, depth = max_defect
                            
                            # 获取关键点
                            start_point = tuple(contour[s_idx][0])
                            end_point = tuple(contour[e_idx][0])
                            far_point = tuple(contour[f_idx][0])
                            
                            # 计算箭头方向向量
                            tail_mid = ((start_point[0] + end_point[0]) // 2, 
                                        (start_point[1] + end_point[1]) // 2)
                            
                            # 计算从尾部中点指向尖端的向量
                            direction_vector = (far_point[0] - tail_mid[0], 
                                               far_point[1] - tail_mid[1])
                            
                            # 计算向量长度
                            vector_length = np.sqrt(direction_vector[0]**2 + direction_vector[1]**2)
                            
                            if vector_length > 0:
                                # 计算角度（用于显示）
                                angle = np.arctan2(direction_vector[1], direction_vector[0])
                                angle_deg = np.degrees(angle)
                                self.current_angle = angle_deg
                                
                                # 使用向量分量比值判断方向，更稳定
                                x_ratio = direction_vector[0] / vector_length
                                
                                if x_ratio > self.direction_threshold:
                                    self.current_direction = "right"
                                    arrow_detected = True
                                elif x_ratio < -self.direction_threshold:
                                    self.current_direction = "left"
                                    arrow_detected = True
                                
                                # 在图像上绘制检测结果
                                cv2.line(cv_image, start_point, far_point, (0, 255, 255), 2)
                                cv2.line(cv_image, end_point, far_point, (0, 255, 255), 2)
                                cv2.circle(cv_image, far_point, 5, (0, 0, 255), -1)
                                cv2.circle(cv_image, start_point, 5, (255, 0, 0), -1)
                                cv2.circle(cv_image, end_point, 5, (255, 0, 0), -1)
                                cv2.circle(cv_image, tail_mid, 5, (0, 255, 0), -1)
                                cv2.arrowedLine(cv_image, tail_mid, far_point, (0, 255, 0), 3)
                                
                                # 显示方向文本
                                cv2.putText(cv_image, f"{self.current_direction} {angle_deg:.1f} deg",
                                            (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            
            # 显示处理后的图像
            cv2.imshow("Green Arrow Detection", cv_image)
            cv2.waitKey(1)
            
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