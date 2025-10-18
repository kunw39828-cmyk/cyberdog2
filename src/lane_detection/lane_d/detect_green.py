#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

class GreenArrowDetector(Node):
    def __init__(self):
        super().__init__('green_arrow_detector')
        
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
        
        # 创建方向发布器
        self.direction_pub = self.create_publisher(
            String,
            '/arrow_direction',
            10
        )
        
        # 创建OpenCV窗口
        cv2.namedWindow('Green Arrow Detection', cv2.WINDOW_NORMAL)
        
        # 初始化CvBridge
        self.bridge = CvBridge()
        
        # 初始化方向状态
        self.current_direction = "未检测到箭头"
        self.last_direction = None
        
        # 创建定时器，定期发布方向信息
        self.timer = self.create_timer(0.1, self.publish_direction)
        
        self.get_logger().info('绿色箭头检测节点已启动')

    def get_direction_text(self, angle_deg):
        """根据角度判断方向"""
        # 将角度标准化到-180到180度之间
        angle_deg = angle_deg % 360
        if angle_deg > 180:
            angle_deg -= 360
            
        # 定义方向判断的阈值
        left_threshold = -30  # 小于这个角度认为是左转
        right_threshold = 30  # 大于这个角度认为是右转
        
        if angle_deg < left_threshold:
            return "左转"
        elif angle_deg > right_threshold:
            return "右转"
        else:
            return "直行"

    def publish_direction(self):
        """发布当前检测到的方向"""
        if self.current_direction != self.last_direction:
            msg = String()
            msg.data = self.current_direction
            self.direction_pub.publish(msg)
            self.last_direction = self.current_direction
            self.get_logger().info(f'发布方向: {self.current_direction}')

    def image_callback(self, msg):
        try:
            # 将ROS图像消息转换为OpenCV格式
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # 转换到HSV颜色空间
            hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
            
            # 定义绿色的HSV范围
            lower_green = np.array([35, 50, 50])
            upper_green = np.array([85, 255, 255])
            
            # 创建绿色掩码
            green_mask = cv2.inRange(hsv, lower_green, upper_green)
            
            # 形态学操作
            kernel = np.ones((5,5), np.uint8)
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_OPEN, kernel)
            green_mask = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, kernel)
            
            # 查找轮廓
            contours, _ = cv2.findContours(green_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            # 创建结果图像
            result_image = cv_image.copy()
            
            # 重置当前方向
            self.current_direction = "未检测到箭头"
            
            # 处理每个轮廓
            for contour in contours:
                # 计算轮廓面积
                area = cv2.contourArea(contour)
                
                # 过滤小面积区域
                if area < 100:
                    continue
                
                # 获取轮廓的凸包
                hull = cv2.convexHull(contour)
                
                # 计算轮廓的边界框
                x, y, w, h = cv2.boundingRect(contour)
                
                # 计算轮廓的质心
                M = cv2.moments(contour)
                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cy = int(M["m01"] / M["m00"])
                    
                    # 计算箭头方向
                    # 使用凸包点集计算主方向
                    if len(hull) > 2:
                        # 找到最远的两个点
                        max_dist = 0
                        far_points = None
                        for i in range(len(hull)):
                            for j in range(i+1, len(hull)):
                                dist = cv2.norm(hull[i] - hull[j])
                                if dist > max_dist:
                                    max_dist = dist
                                    far_points = (hull[i][0], hull[j][0])
                        
                        if far_points is not None:
                            # 计算方向向量
                            direction = far_points[1] - far_points[0]
                            angle = np.arctan2(direction[1], direction[0])
                            angle_deg = np.degrees(angle)
                            
                            # 获取方向文本
                            direction_text = self.get_direction_text(angle_deg)
                            self.current_direction = direction_text
                            
                            # 绘制箭头
                            cv2.arrowedLine(result_image, 
                                          (cx, cy),
                                          (int(cx + 50*np.cos(angle)), int(cy + 50*np.sin(angle))),
                                          (0, 255, 0), 2)  # 绿色箭头
                            
                            # 显示角度和方向信息
                            info_text = f'角度: {angle_deg:.1f}° 方向: {direction_text}'
                            cv2.putText(result_image, 
                                      info_text,
                                      (x, y-10),
                                      cv2.FONT_HERSHEY_SIMPLEX,
                                      0.5,
                                      (0, 255, 0),  # 绿色文字
                                      2)
                            
                            # 在图像中心显示方向信息
                            center_text = f'检测到箭头: {direction_text}'
                            cv2.putText(result_image,
                                      center_text,
                                      (result_image.shape[1]//2 - 100, 30),
                                      cv2.FONT_HERSHEY_SIMPLEX,
                                      1,
                                      (0, 255, 0),
                                      2)
                
                # 绘制轮廓
                cv2.drawContours(result_image, [contour], -1, (0, 255, 0), 2)  # 绿色轮廓
                cv2.drawContours(result_image, [hull], -1, (255, 0, 0), 2)  # 蓝色凸包
            
            # 显示结果
            cv2.imshow('Green Arrow Detection', result_image)
            cv2.waitKey(1)
            
        except Exception as e:
            self.get_logger().error(f'图像处理错误: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = GreenArrowDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()