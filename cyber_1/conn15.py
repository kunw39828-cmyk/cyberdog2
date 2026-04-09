#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.msg import TouchStatus
from protocol.msg import MotionServoCmd
import math
from math import atan2, asin, degrees
import time
from msgs_lane.srv import Qrcode
import threading
from protocol.srv import AudioTextPlay
import os
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
import numpy as np
from msgs_lane.srv import ArrowDetection
from nav_msgs.msg import Odometry
from math import atan2, asin, degrees
import time

class DogMotionControl(Node):
    def __init__(self):
        super().__init__('dog_motion_control')
        self.voice_client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play')
        self.arrow_client = self.create_client(ArrowDetection, 'arrowdetection')
        
        self.motion_pub = self.create_publisher(MotionServoCmd, '/motion_servo_cmd', 10)

        self.voice_lock = threading.Lock()

        self.create_subscription(
            TouchStatus,
            '/mi_desktop_48_b0_2d_7b_02_ee/touch_status',
            self.touch_callback,
            10
        )
        

        
        self.image_sub = self.create_subscription(
            Image,
            '/image_rgb',
            self.image_callback,
            qos_profile=rclpy.qos.QoSProfile(depth=1)
        )
        
        self.bridge = CvBridge()
        
        # PID控制参数
        self.kp = 0.5
        self.ki = 0.002
        self.kd = 0.3
        self.last_error = 0.0
        self.error_sum = 0.0
        
        # 运动参数
        self.forward_speed = 0.25  # 前进速度
        self.max_turn_speed = 0.5  # 最大转向速度
        self.line_center = None  # 黄线中心位置
        self.error_history = []  # 添加误差历史记录
        self.max_history = 5     # 保存最近5帧的误差
        
        
        self.qr1 = "A-1"
        self.qr2 = "B-1"
        self.qr_client = self.create_client(Qrcode, 'Qrcode')
        self.is_stage3 = False
        self.is_stage5 = False
        self.is_stage6 = False
        self.is_stage7 = False
        self.is_sitting = True
        self.is_touch_action_in_progress = False
        self.last_touch_time = 0.0
        self.touch_cooldown = 2.0
        self.is_sequence_running = False
        self.sequence_lock = threading.Lock()
        self.touch_event_for_stage2 = threading.Event()
        self.is_waiting_for_touch_to_proceed = False
        
        
        self.green_area_threshold = 1200  # 绿色区域面积阈值
        self.defect_threshold = 20       # 凸性缺陷深度阈值
        self.direction_threshold = 0.2   # 方向判断阈值
        self.yellow_area_threshold = 3000
        self.has_green = False

        self.is_arrow = False
        self.arrow_direction = "right"
        self.has_yellow = False
        
        self.odom_subscription = None
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_started = False
        self.is_stage8 = False                    # Stage8状态标识
        self.stage8_start_time = None            # 开始时间
        self.stage8_timeout = 65.0               # 20秒超时

        self.get_logger().info('? 控制节点已启动，协调主线任务与触摸控制。')

    def perform_stand_up(self):
        with self.sequence_lock:
            if not self.is_sitting: return
            self.get_logger().info('执行动作：站立...')
            self.stand_up()
            time.sleep(2.5)
            self.is_sitting = False
            self.get_logger().info('状态更新：当前为站立姿态。')

    def perform_sit_down(self):
        with self.sequence_lock:
            if self.is_sitting: return
            self.get_logger().info('执行动作：坐下...')
            self.sit_down()
            time.sleep(2.5)
            self.is_sitting = True
            self.get_logger().info('状态更新：当前为坐下姿态。')

    def touch_callback(self, msg: TouchStatus):
        self.get_logger().info("--- 触摸回调已触发 ---")
        current_time = self.get_clock().now().to_msg().sec

        if self.is_sequence_running:
            self.get_logger().warn('正在执行主线任务，触摸操作暂时禁用。')
            return

        if (current_time - self.last_touch_time < self.touch_cooldown or self.is_touch_action_in_progress):
            return
            
        self.last_touch_time = current_time
        self.is_touch_action_in_progress = True
        self.get_logger().info('?? 检测到触摸指令，开始处理...')
        
        thread = threading.Thread(target=self.execute_touch_action, daemon=True)
        thread.start()
        
    def start_odom_subscription(self):
        """开始订阅里程计"""
        if self.odom_subscription is None:
            self.odom_subscription = self.create_subscription(
                Odometry,
                '/mi_desktop_48_b0_2d_7b_02_f3/odom_out',
                self.odom_callback,
                10
            )
            self.get_logger().info('开始订阅里程计数据')
            
    def start_stage8(self):
        """启动Stage8并开始计时"""
        self.is_stage8 = True
        self.stage8_start_time = self.get_clock().now().to_msg().sec
        self.get_logger().info(f'Stage8已启动，超时时间设置为{self.stage8_timeout}秒')
    
    
    def stop_stage8(self):
        """停止Stage8"""
        if self.is_stage8:
            elapsed_time = self.get_clock().now().to_msg().sec - self.stage8_start_time
            self.get_logger().info(f'Stage8已停止，执行时间: {elapsed_time:.1f}秒')
        self.is_stage8 = False
        self.stage8_start_time = None
    
    def get_stage8_remaining_time(self):
        """获取Stage8剩余时间"""
        if not self.is_stage8 or self.stage8_start_time is None:
            return 0.0
        
        current_time = self.get_clock().now().to_msg().sec
        elapsed_time = current_time - self.stage8_start_time
        remaining_time = max(0.0, self.stage8_timeout - elapsed_time)
        return remaining_time
    
    def is_stage8_timeout_approaching(self, warning_threshold=5.0):
        """检查Stage8是否接近超时"""
        remaining_time = self.get_stage8_remaining_time()
        return remaining_time <= warning_threshold and remaining_time > 0.0
            
    def odom_callback(self, msg):
        """里程计回调函数"""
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

        # 更新当前位置
        self.current_x = x
        self.current_y = y
        self.current_yaw = yaw_deg
        
        # 如果是第一次收到数据，记录起始位置
        if not self.odom_started:
            self.start_x = x
            self.start_y = y
            self.start_yaw = yaw_deg
            self.odom_started = True
            #self.get_logger().info(f'记录起始位置 -> x: {x:.2f}, y: {y:.2f}, Yaw: {yaw_deg:.1f}°')
        
        #self.get_logger().info(
        #    f"当前位置 -> x: {x:.2f}, y: {y:.2f}, Yaw: {yaw_deg:.1f}°"
        #)
        
    def calculate_total_distance(self):
        """计算总移动距离"""
        if not self.odom_started:
            self.get_logger().warn('里程计数据未开始记录')
            return 0.0
            
        # 计算直线距离
        dx = self.current_x - self.start_x
        dy = self.current_y - self.start_y
        distance = math.sqrt(dx*dx + dy*dy)
        
        # 计算角度变化
        angle_change = abs(self.current_yaw - self.start_yaw)
        if angle_change > 180:
            angle_change = 360 - angle_change
            
        self.get_logger().info(f'起始位置: x={self.start_x:.2f}, y={self.start_y:.2f}, yaw={self.start_yaw:.1f}°')
        self.get_logger().info(f'结束位置: x={self.current_x:.2f}, y={self.current_y:.2f}, yaw={self.current_yaw:.1f}°')
        self.get_logger().info(f'总移动距离: {distance:.2f}米')
        self.get_logger().info(f'总角度变化: {angle_change:.1f}度')
        
        return distance
        
        
    def process_image(self, cv_image, color):
        """处理图像并检测黄色区域"""
        # 重置检测状态
        
        self.max_yellow_area = 0.0
        
        # 获取图像尺寸
        height, width = cv_image.shape[:2]
        
        # 定义上半部分区域 (只处理上半部分)
        upper_height = int(height * 0.5)
        roi = cv_image[0:upper_height, 0:width]
        
        # 检测黄色区域
        yellow_mask = self.detect_regions(roi, color)
        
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
        
        
    def image_callback(self, msg):
        """处理图像回调"""
        cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        current_time = self.get_clock().now().to_msg().sec
        #是否在stage3上
        color = "green"
        if self.is_stage8 and self.stage8_start_time is not None or self.is_stage3:
            elapsed_time = current_time - self.stage8_start_time
            if elapsed_time > self.stage8_timeout:
                # 自动停止Stage8的运动
                self.is_stage8 = False
                self.is_stage3 = False
                self.turn_right(0.1*math.pi)
                green_mask = self.detect_regions(cv_image,color)
                green_area = np.count_nonzero(green_mask)
            
                # 检查绿色区域面积
                self.has_green = green_area >= self.green_area_threshold
        
        if self.is_stage3 or self.is_stage5 or self.is_stage8:
            
            
            # 检测绿色区域
           
        
            #如果没有绿色就执行黄线
            if not self.has_green and not self.is_arrow or self.is_stage5 and not self.has_yellow:
                

                # 检测最近的可行驶区域
                center_x, center_y, distance, result_image, area_size = self.detect_nearest_area(cv_image)
                
                if center_x is not None:
                    # 计算控制命令
                    turn_speed, forward_speed = self.calculate_control(
                        center_x, center_y, distance, cv_image.shape[1])
                    
                    # 创建并发送控制命令
                    msg = self.create_motion_msg(forward_speed, 0.0, turn_speed)
                    self.motion_pub.publish(msg)
                    
                    # 计算PID各项的贡献
                    center_error = (center_x - cv_image.shape[1]/2) / (cv_image.shape[1]/2)
                    p_term = self.kp * center_error
                    i_term = self.ki * self.error_sum
                    d_term = self.kd * (center_error - self.last_error)
                    
                    # 计算趋势因子
                    trend_factor = 0.0
                    if len(self.error_history) >= 3:
                        recent_trend = (self.error_history[-1] - self.error_history[-3]) / 2.0
                        trend_factor = recent_trend * 0.5
                    
                    self.get_logger().info(
                        f'中心点: ({center_x}, {center_y}), ' 
                        f'距离: {int(distance)}px, '
                        f'速度: {forward_speed:.2f}, '
                        f'转向: {turn_speed:.2f}, '
                        f'误差: {center_error:.3f}, '
                        f'P:{p_term:.3f} I:{i_term:.3f} D:{d_term:.3f} T:{trend_factor:.3f}'
                    )
                    
                    
                    
                    
                    
                else:
                    # 没有检测到有效区域，停止
                    msg = self.create_motion_msg(0.0, 0.0, 0.0)
                    self.motion_pub.publish(msg)
                    self.get_logger().warn('未检测到有效区域，停止运动')
                
                # 显示结果
                #cv2.imshow('Area Detection', result_image)
                #cv2.waitKey(1)
                if self.is_stage5:
                    color = "yellow"
                    # 检测黄色区域
                    self.process_image(cv_image, color)
  
            #有绿色，开始检测箭头       
            else:
                self.arrow_areas = []
                self.arrow_directions = []
                self.arrow_angles = []

                if not self.is_arrow:
                    
                    self.turn_right(0.1*math.pi)
                    time.sleep(1.0)
                    self.detect_arrows(cv_image, green_mask)
                    

            
                # 显示结果
                self.display_results(cv_image, green_mask, green_area)
            
              

        
    
    
    def detect_regions(self, image, color):
        """检测绿色区域并返回掩膜"""
        # 转换到HSV颜色空间
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        lower_green = np.array([40, 80, 80])
        upper_green = np.array([80, 255, 255])
        
        if color == "yellow":
            lower = np.array([20, 100, 100])
            upper = np.array([80, 255, 255])
            
        else: 
            # 定义绿色HSV范围
            lower = np.array([40, 80, 80])
            upper = np.array([80, 255, 255])
        
        # 创建绿色掩膜
        mask = cv2.inRange(hsv, lower, upper)
        
        # 形态学操作优化
        kernel_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        kernel_close = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))
        
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close)
        
        return mask
        
    
    def detect_arrows(self, image, green_mask):
        """检测绿色箭头并记录其属性和面积"""
        # 查找轮廓
        height, width = green_mask.shape[:2]
            
        # 只取图像的上部分
        top = height//100 
        #top = height // 12
        bottom = height // 3  
        left = width // 6     
        right = width * 3 // 4

        
        # 裁剪图像
        roi = green_mask[top:bottom, left:right]
        
        roi_height, roi_width = roi.shape[:2]
        enlarged = cv2.resize(roi, (roi_width*6, roi_height*6), interpolation=cv2.INTER_CUBIC)
        
        
        # 查找轮廓
        contours, _ = cv2.findContours(enlarged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        
        # 只处理面积最大的轮廓（假设只有一个箭头）
        if contours:
            # 按面积排序，取最大轮廓
            contours = sorted(contours, key=cv2.contourArea, reverse=True)
            contour = contours[0]
            
            # 计算轮廓面积
            area = cv2.contourArea(contour)
            self.arrow_areas.append(float(area))
            
            # 计算凸包
            hull = cv2.convexHull(contour, returnPoints=False)
            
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
                            # 计算角度
                            angle = np.arctan2(direction_vector[1], direction_vector[0])
                            angle_deg = np.degrees(angle)
                            self.arrow_angles.append(float(angle_deg))
                            
                            # 使用向量分量比值判断方向
                            x_ratio = direction_vector[0] / vector_length
                            y_ratio = direction_vector[1] / vector_length
                            
                            direction = "unknown"
                            if abs(x_ratio) > abs(y_ratio):
                                if x_ratio > self.direction_threshold:
                                    direction = "right"
                                    self.play_voice_safe("准备向右转")
                                elif x_ratio < -self.direction_threshold:
                                    direction = "left"
                                    self.play_voice_safe("准备向左转")
                            else:
                                if y_ratio > self.direction_threshold:
                                    direction = "down"
                                elif y_ratio < -self.direction_threshold:
                                    direction = "up"
                            
                            # 标记检测到箭头
                            self.is_arrow = True
                            self.arrow_direction = direction
                            self.is_stage3 = False

                            
                            # 在图像上绘制结果
                            cv2.line(image, start_point, far_point, (0, 255, 255), 2)
                            cv2.line(image, end_point, far_point, (0, 255, 255), 2)
                            cv2.circle(image, far_point, 5, (0, 0, 255), -1)
                            cv2.circle(image, start_point, 5, (255, 0, 0), -1)
                            cv2.circle(image, end_point, 5, (255, 0, 0), -1)
                            cv2.circle(image, tail_mid, 5, (0, 255, 0), -1)
                            cv2.arrowedLine(image, tail_mid, far_point, (0, 255, 0), 2)
                            

    def display_results(self, image, green_mask, green_area):
        """在图像上显示检测结果"""
        # 显示状态信息
        status_y = 30
        cv2.putText(image, f"Green area: {green_area} (Threshold: {self.green_area_threshold})", 
                   (20, status_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        
        if self.has_green:
            status_y += 30
            cv2.putText(image, f"Arrow detected: {'Yes' if self.is_arrow else 'No'}", 
                       (20, status_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            
            if self.is_arrow:
                # 显示箭头信息
                for i, (area, direction, angle) in enumerate(zip(
                    self.arrow_areas, self.arrow_directions, self.arrow_angles)):
                    
                    info_text = f"Direction: {direction}, Angle: {angle:.1f}deg, Area: {int(area)}"
                    status_y += 30
                    cv2.putText(image, info_text, 
                               (20, status_y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        
        # 显示绿色掩膜
        green_display = cv2.cvtColor(green_mask, cv2.COLOR_GRAY2BGR)
        combined = np.hstack((image, green_display))
        
        # 显示处理后的图像
        cv2.imshow("Green Arrow Detection", combined)
        cv2.waitKey(1)
    
    
    
    
    
    def detect_nearest_area(self, image):
        """检测最近的可行驶区域并寻找无障碍路径"""
        current_time = self.get_clock().now().to_msg().sec
        try:
            height, width = image.shape[:2]
            
            # 只分析图像最下方区域
            roi_height = int(height * 0.3)
            roi_y = height - roi_height
            roi = image[roi_y:height, :]
            
            # 转换到HSV颜色空间并检测黄线
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            yellow_mask = cv2.inRange(hsv, 
                                    np.array([20, 100, 100]), 
                                    np.array([80, 255, 255]))
            
            # 形态学处理
            kernel = np.ones((5,5), np.uint8)
            yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_OPEN, kernel)
            yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_CLOSE, kernel)
            
            # 获取可行驶区域
            walkable_mask = cv2.bitwise_not(yellow_mask)
            
            # 找到所有连通区域
            num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(walkable_mask)
            
            # 找到最近的有效区域
            valid_areas = []
            for i in range(1, num_labels):
                x, y, w, h, area = stats[i]
                if area < 20:  # 过滤小区域
                    continue
                if y + h >= roi_height - 5:  # 确保区域接触底边
                    valid_areas.append({
                        'id': i,
                        'x': x,
                        'y': y,
                        'w': w,
                        'h': h,
                        'center': centroids[i],
                        'area': area
                    })
            
            if not valid_areas:
                return None, None, None, image, 0.0
                
            result_image = image.copy()
            best_path = None
            min_cost = float('inf')
            
            # 机器人当前位置（图像底部中心）
            robot_x = width // 2
            robot_y = height
            
            # 为每个有效区域寻找最佳路径
            for area in valid_areas:
                center_x, center_y = area['center']
                center_x = int(center_x)
                center_y = int(center_y) + roi_y
                
                
                
                 # 检查边界连接情况并计算补偿
                compensation_x = 0
                roi_width = width
                
                # 检查是否连接到左边界
                if area['x'] <= 5:  # 区域左边界接近图像左边界
                    compensation_x = 41#向右补偿30像素
                    self.get_logger().info(f'检测到左边界连接，向右补偿{compensation_x}像素')
                
                # 检查是否连接到右边界
                elif area['x'] + area['w'] >= roi_width - 5:  # 区域右边界接近图像右边界
                    compensation_x = -41# 向左补偿30像素
                    self.get_logger().info(f'检测到右边界连接，向左补偿{compensation_x}像素')
                
                # 应用补偿
                adjusted_center_x = center_x + compensation_x
                
                # 确保补偿后的位置在图像范围内
                adjusted_center_x = np.clip(adjusted_center_x, 0, width - 1)
                
                # 检查直线路径是否可行
                path_clear = True
                path_points = self.get_line_points(robot_x, robot_y, adjusted_center_x, center_y)
                
                
                for px, py in path_points:
                    if py >= roi_y:  # 只检查ROI区域内的点
                        # 将全局坐标转换为ROI坐标
                        local_y = py - roi_y
                        if local_y >= 0 and local_y < roi_height:
                            if yellow_mask[local_y, px] > 0:
                                path_clear = False
                                break
                
                # 计算路径代价（考虑距离和转向角度）
                distance = np.sqrt((adjusted_center_x - robot_x)**2 + (center_y - robot_y)**2)
                angle = abs(np.arctan2(center_y - robot_y, adjusted_center_x - robot_x))
                path_cost = distance + angle * 50  # 角度权重可调整
                
                # 如果路径无障碍且代价更低，更新最佳路径
                if path_clear and path_cost < min_cost:
                    min_cost = path_cost
                    best_path = {
                        'area': area,
                        'center_x': adjusted_center_x,
                        'center_y': center_y,
                        'distance': distance,
                        'points': path_points,
                        'original_center_x': center_x,
                        'compensation': compensation_x
                    }
            
            # 绘制结果
            if best_path is not None:
                area = best_path['area']
                area_mask = (labels == area['id']).astype(np.uint8) * 255
                
                # 显示可行驶区域
                result_image[roi_y:height, :][area_mask > 0] = \
                    cv2.addWeighted(
                        result_image[roi_y:height, :][area_mask > 0],
                        0.7,
                        np.full_like(
                            result_image[roi_y:height, :][area_mask > 0],
                            [0, 255, 0]
                        ),
                        0.3,
                        0
                    )
                
                # 绘制最佳路径
                for px, py in best_path['points']:
                    cv2.circle(result_image, (px, py), 1, (0, 255, 255), -1)
                    
                    
                # 绘制原始中心点（如果与调整后的中心点不同）
                if 'original_center_x' in best_path and best_path['compensation'] != 0:
                    cv2.circle(result_image, 
                            (best_path['original_center_x'], best_path['center_y']), 
                            3, (255, 0, 0), -1)  # 蓝色表示原始中心点
                
                
                # 绘制目标点
                cv2.circle(result_image, 
                        (best_path['center_x'], best_path['center_y']), 
                        5, (0, 0, 255), -1)
                        
                # 显示距离信息和补偿信息
                info_text = f'Distance: {int(best_path["distance"])}px'
                if best_path['compensation'] != 0:
                    info_text += f', Compensation: {best_path["compensation"]}px'
                
                # 显示距离信息
                cv2.putText(result_image, 
                        f'Distance: {int(best_path["distance"])}px',
                        (10, height-20),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2)
                
                return (best_path['center_x'], 
                    best_path['center_y'], 
                    best_path['distance'], 
                    result_image,
                    best_path['area']['area']
                    )
                
            return None, None, None, result_image, 0.0
            
        except Exception as e:
            self.get_logger().error(f'区域检测错误: {str(e)}')
            return None, None, None, image, 0.0
    
    def get_line_points(self, x1, y1, x2, y2):
        """获取两点之间的所有点（Bresenham算法）"""
        points = []
        dx = abs(x2 - x1)
        dy = abs(y2 - y1)
        x, y = x1, y1
        sx = 1 if x2 > x1 else -1
        sy = 1 if y2 > y1 else -1
        
        if dx > dy:
            err = dx / 2.0
            while x != x2:
                points.append((x, y))
                err -= dy
                if err < 0:
                    y += sy
                    err += dx
                x += sx
        else:
            err = dy / 2.0
            while y != y2:
                points.append((x, y))
                err -= dx
                if err < 0:
                    x += sx
                    err += dy
                y += sy
                
        points.append((x2, y2))
        return points
    
    def calculate_control(self, center_x, center_y, distance, image_width):
        """根据区域中心计算控制命令"""
        try:
            if center_x is None or center_y is None:
                return 0.0, 0.0
            
            # 增大PID基础参数
            """
            self.kp = 0.5  # 增大比例系数
            self.ki = 0.0008  # 略微增大积分系数
            self.kd = 0.9  # 增大微分系数
            """
            self.kp = 0.75  # 增大比例系数
            self.ki = 0.0008 # 略微增大积分系数
            self.kd = 0.75  # 增大微分系数
            
            # 计算横向偏差
            center_error = (center_x - image_width/2) / (image_width/2)
            
            
            
            # 添加更强的非线性响应
            if abs(center_error) < 0.1:  # 小偏差时增强响应
                center_error *= 3.0
            elif abs(center_error) > 0.3:  # 大偏差时进一步增强响应
                center_error *= 1.5
            
            # 更新误差历史
            self.error_history.append(center_error)
            if len(self.error_history) > self.max_history:
                self.error_history.pop(0)
            
            # 计算误差变化趋势（预测性控制）
            trend_factor = 0.0
            if len(self.error_history) >= 3:
                recent_trend = (self.error_history[-1] - self.error_history[-3]) / 2.0
                trend_factor = recent_trend * 0.5  # 增大趋势预测权重
            
            # PID控制转向
            p_term = self.kp * center_error
            self.error_sum = np.clip(self.error_sum + center_error, -100, 100)  # 进一步增大积分限制范围
            i_term = self.ki * self.error_sum
            d_term = self.kd * (center_error - self.last_error)
            
            # 增大转向响应，加入预测性控制
            turn_speed = -(p_term + i_term + d_term + trend_factor)
            self.max_turn_speed = 2.0  # 极大幅增大最大转向速度
            
            # 根据距离和转向需求调整速度
            max_distance = 200  # 最大参考距离
            distance_factor = min(1.0, distance / max_distance)
            
            # 更激进的转向时降速策略
            turn_magnitude = abs(turn_speed)
            if turn_magnitude > 0.1:  # 进一步降低转向阈值，更早开始降速
                speed_reduction = min(0.7, turn_magnitude * 0.6)  # 最多降低70%速度，更激进的降速
                forward_speed = self.forward_speed * (1 - distance_factor * 0.1) * (1 - speed_reduction)
            else:
                forward_speed = self.forward_speed * (1 - distance_factor * 0.1)
            
            # 限制速度范围
            turn_speed = np.clip(turn_speed, -self.max_turn_speed, self.max_turn_speed)
            forward_speed = np.clip(forward_speed, 0.05, self.forward_speed)  # 进一步降低最小速度限制

            
            self.last_error = center_error
            
            return turn_speed, forward_speed
            
        except Exception as e:
            self.get_logger().error(f'控制计算错误: {str(e)}')
            return 0.0, 0.0
    
    
        
    def execute_touch_action(self):
        try:
            if self.is_sitting:
                self.play_voice_safe('我起来了！')
                self.perform_stand_up()
                if self.is_waiting_for_touch_to_proceed:
                    self.get_logger().info("触摸指令已收到，即将开始 Stage 2！")
                    self.is_waiting_for_touch_to_proceed = False
                    self.touch_event_for_stage2.set()
                    self.is_stage7 = True
            else:
                self.play_voice_safe('我坐下了！')
                self.perform_sit_down()
        except Exception as e:
            self.get_logger().error(f'?? 触摸动作执行失败: {str(e)}')
            self.play_voice_safe('动作执行出错')
        finally:
            self.is_touch_action_in_progress = False

    def execute_motion_sequence(self):
        try:

            self.is_sequence_running = True
            time.sleep(2.0)
            
            self.stage1()
            
            self.get_logger().info("========== Stage 1 完成, 等待触摸指令以继续 Stage 2 ==========")
            self.play_voice_safe("等待操作")
            self.is_waiting_for_touch_to_proceed = True
            
            self.is_sequence_running = False
            self.touch_event_for_stage2.wait()
            
            self.is_sequence_running = True
            self.get_logger().info("========== 信号已收到，即将从等待中恢复并执行 Stage 2 ==========")
            
            self.stage2()
            
            self.is_stage3 = True
            self.stage8_start_time = self.get_clock().now().to_msg().sec
            
            
            while self.is_stage3:
                time.sleep(0.1)
                
            self.stage4()
            self.stage5()

            self.stage6()
            
            

            self.play_voice_safe("等待操作")
            self.is_waiting_for_touch_to_proceed = True
            
            self.is_sequence_running = False
            self.touch_event_for_stage2.wait()
            
            self.is_sequence_running = True
            self.get_logger().info("========== 信号已收到，即将从等待中恢复并执行 Stage 7 ==========")
            self.is_stage7 = False
            while self.is_stage7:
                time.sleep(0.5)
                
            
            self.stage7()
            
            
            

        except Exception as e:
            self.get_logger().error(f'主线任务执行过程中发生严重错误: {str(e)}')
        finally:
            self.is_sequence_running = False
            self.is_waiting_for_touch_to_proceed = False
            self.get_logger().info("========== 主线任务结束，节点转入待机模式，触摸控制已完全激活 ==========")
            self.play_voice_safe("所有任务已完成")

    def stage1(self):
        try:
            self.perform_stand_up()
            self.get_logger().info('Moving forward 1.0m...')
            self.move_forward(1.1)
            time.sleep(1.0)
            self.get_logger().info('Turning right 90 degrees...')
            self.turn_right(0.54*math.pi)
            time.sleep(1.0)
            self.get_logger().info('Moving forward 1.0m...')
            self.move_forward(1.1)
            time.sleep(3.0)
            
            if not self.qr_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().error('QR码服务不可用')
                return
            self.get_logger().info('等待扫描QR码...')
            request = Qrcode.Request()
            future = self.qr_client.call_async(request)
            
            # --- 关键修正: 使用被动轮询替代主动旋转 ---
            self.get_logger().info('二维码请求已发送，正在被动等待结果...')
            while rclpy.ok() and not future.done():
                time.sleep(0.1) # 释放CPU，让主线程的 spin() 去处理消息

            if future.done():
                self.get_logger().info('二维码结果已收到。')
                response = future.result()
                if response and response.success:
                    self.get_logger().info(f'检测到QR码: {response.content}')
                    self.move_forward(0.5)
                    time.sleep(0.5)
                    self.qr1 = response.content
                    if response.content == 'A-1':
                        self.play_voice_safe("识别到"+response.content)
                        self.get_logger().info('执行右转序列...')
                        self.turn_right(0.2*math.pi)
                        time.sleep(1.0)
                        self.move_forward(0.7)
                        time.sleep(0.7)
                        self.turn_right(0.5*math.pi)
                        self.move_forward(0.78)
                        self.turn_right(0.4*math.pi)
                        self.move_forward(0.85)
                        time.sleep(0.6)
                        self.perform_sit_down()
                        self.play_voice_safe("A区库位1")
                    elif response.content == 'A-2':
                        self.play_voice_safe("识别到"+response.content)
                        self.get_logger().info('执行左转序列...')
                        self.turn_left(0.3*math.pi)
                        time.sleep(1.0)
                        self.move_forward(0.8)
                        time.sleep(0.7)
                        self.turn_left(0.4*math.pi)
                        self.move_forward(0.6)
                        time.sleep(1.0)
                        self.turn_left(0.4*math.pi)
                        time.sleep(0.6)
                        self.move_forward(0.85)
                        time.sleep(1.8)
                        self.perform_sit_down()
                        time.sleep(1.8)
                        self.play_voice_safe("A区库位2")
                    else:
                        self.play_voice_safe(f'未知的QR码内容: {response.content}')
                        self.get_logger().info('执行左转序列...')
                        self.turn_left(0.2*math.pi)
                        time.sleep(1.0)
                        self.move_forward(0.7)
                        time.sleep(0.7)
                        self.turn_left(0.97*math.pi)
                        time.sleep(0.6)
                        self.move_backward(0.5)
                        time.sleep(1.8)
                        self.perform_sit_down()
                        time.sleep(1.8)
                        self.play_voice_safe("A区库位2")
                else:
                    self.play_voice_safe('未检测到二维码，执行预设左转序列...')
                    self.turn_left(0.2*math.pi)
                    time.sleep(2.0)
                    self.move_forward(2.1)
                    time.sleep(2.5)
                    self.perform_sit_down()
                    self.play_voice_safe("A区库位1")
        except Exception as e:
            self.get_logger().error(f'Error during stage1: {str(e)}')
            self.stop()
            
    def stage2(self):
        try:
            if self.is_sitting:
                self.perform_stand_up()
            if self.qr1 == "A-1":
                self.move_backward(1.0)
                time.sleep(0.5)
                self.turn_right(0.56 * math.pi)
                time.sleep(0.5)
                self.move_forward(0.95)
                self.turn_left(0.5 * math.pi)
                self.move_forward(1.6)
                self.turn_right(0.5 * math.pi)
                time.sleep(1.5)
                self.move_forward(0.7)
                time.sleep(1.5)
            elif self.qr1 == "A-2":
                self.move_backward(1.0)
                time.sleep(0.5)
                self.turn_left(0.55* math.pi)
                time.sleep(0.5)
                self.move_forward(1.2)
                self.turn_right(0.5 * math.pi)
                self.move_forward(1.3)
                self.turn_right(0.5 * math.pi)
                time.sleep(1.5)
                self.move_forward(0.1)
                time.sleep(1.5)
            self.get_logger().info("Stage 2 运动完成。")
            self.perform_sit_down()
             
        except Exception as e:
            self.get_logger().error(f'Error during stage2: {str(e)}')
            self.stop()
            
    #检测到箭头后转弯
    def stage4(self):
        self.move_forward(1.0)
        time.sleep(0.3)
        if self.arrow_direction=="left":
            self.play_voice_safe('左转中...')
            self.turn_left(0.5 * math.pi)
            time.sleep(0.5)
            self.move_forward(1.2)
            time.sleep(1.2)
            self.turn_left(0.52 * math.pi)
            time.sleep(0.5)       
        
        else:
            self.play_voice_safe('右转中...')
            self.turn_right(0.51 * math.pi)
            time.sleep(0.5)
            self.move_forward(0.75)
            time.sleep(0.5)
            self.turn_right(0.56* math.pi)
            time.sleep(0.5)
            
     
    def stage5(self):
        self.move_backward(1.0)
        time.sleep(1.0)
        self.turn_right(0.56*math.pi)
        time.sleep(1.0)
        self.move_forward(1.0)
        self.start_odom_subscription()
        
        time.sleep(1.0)
        
        
        self.is_stage5 = True
        
        
        while not self.has_yellow:
           time.sleep(1)
        total_distance = self.calculate_total_distance() 
        for i in range(5, 0, -1):
            self.play_voice_safe(str(i))
            time.sleep(1.0)
         
        self.move_forward(3.8 - total_distance)
        time.sleep(2.0)
        
            
    
    def stage6(self):
        self.move_backward(0.2)  # 0.5米
        self.is_sitting = False
    


        time.sleep(1.0)  # 等待1秒确保完全停止
        
        self.turn_left(0.55*math.pi)
        time.sleep(0.5)
        self.move_forward(0.95)
        
        time.sleep(1.2)
        self.turn_right(0.53*math.pi)
        time.sleep(0.5)
        

        if not self.qr_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('QR码服务不可用')
            return
        self.get_logger().info('等待扫描QR码...')
        
        request = Qrcode.Request()
        future = self.qr_client.call_async(request)
        
        self.get_logger().info('二维码请求已发送，正在被动等待结果...')
        while rclpy.ok() and not future.done():
            time.sleep(0.1) # 释放CPU，让主线程的 spin() 去处理消息

        if future.done():
            self.get_logger().info('二维码结果已收到。')
            response = future.result()
            
            if response.success:
                self.get_logger().info(f'检测到QR码: {response.content}')
                
                if response.content == 'B-1':
                    # 左转序列
                    self.play_voice_safe("转到B-1")
                    self.get_logger().info('执行左转序列...')
                    self.turn_left(0.5*math.pi)
                    time.sleep(1.0)
                    
                    self.move_forward(1.2)
                    time.sleep(0.7)
                    
                    self.turn_right(0.5*math.pi)
                    
                    self.move_forward(1.0)
                    self.perform_sit_down()
                    time.sleep(1.8)
                    self.play_voice_safe("B区库位1")

                elif response.content == 'B-2':
                # 右转序列
                    self.play_voice_safe("转到B-2")
                    self.get_logger().info('执行右转序列...')
                    self.turn_right(0.52*math.pi)
                    time.sleep(1.0)
                
                    self.move_forward(1.2)
                    time.sleep(0.7)
                    
                    self.turn_left(0.52*math.pi)
                    self.move_forward(1.0)
                    self.perform_sit_down()
                    time.sleep(1.8)
                    self.play_voice_safe("B区库位2")
                
                else:
                    self.play_voice_safe(f'未知的QR码内容: {response.content}')
                    self.get_logger().info('执行左转序列...')
                    self.turn_left(0.2*math.pi)
                    time.sleep(1.0)
                
                    self.move_forward(0.7)
                    time.sleep(0.7)

                    self.turn_left(0.97*math.pi)
                    time.sleep(0.6)

                    self.move_backward(0.5)
                    time.sleep(1.8)
                    self.perform_sit_down()
                    time.sleep(1.8)
                    self.play_voice_safe("B区库位2")

              
                
    def stage7(self):
        self.is_siting = False
        print("-------stage7----------")
    
        if self.qr2 == "B-1":
            self.move_backward(1.0)
            self.turn_left(0.5 * math.pi)
            time.sleep(1.0)
            self.move_forward(2.0)
            self.turn_right(0.56 * math.pi)
            time.sleep(1.0)
            self.perform_sit_down()
            time.sleep(1.8)
            self.play_voice("准备装货")
            self.touch_event_for_stage2.wait()
         
    

    
    def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0):
        msg = MotionServoCmd()
        msg.motion_id, msg.value, msg.cmd_type, msg.cmd_source = 308, 2, 1, 2
        msg.vel_des = [vel_x, vel_y, vel_yaw]
        msg.rpy_des, msg.pos_des, msg.acc_des, msg.ctrl_point, msg.foot_pose = [0.0]*3, [0.0]*3, [0.0]*3, [0.0]*3, [0.0]*3
        msg.step_height = [0.05, 0.05]
        return msg
    def play_voice_safe(self, text):
        def call_service():
            with self.voice_lock:
                if not self.voice_client.wait_for_service(timeout_sec=2.0): return
                request = AudioTextPlay.Request()
                request.module_name, request.is_online, request.text = 'default', True, text
                self.voice_client.call_async(request)
        threading.Thread(target=call_service, daemon=True).start()
    def stand_up(self):
        msg = MotionServoCmd()
        msg.motion_id, msg.value, msg.cmd_type, msg.cmd_source = 304, 2, 1, 2
        self.motion_pub.publish(msg)
    def sit_down(self):
        msg = MotionServoCmd()
        msg.motion_id, msg.value, msg.cmd_type, msg.cmd_source = 102, 2, 1, 2
        self.motion_pub.publish(msg)
    def move_forward(self, d, s=0.8):
        st = self.get_clock().now()
        dur = d / s
        while (self.get_clock().now() - st).nanoseconds / 1e9 < dur:
            self.motion_pub.publish(self.create_motion_msg(vel_x=s))
            time.sleep(0.1)
        self.stop()
    def move_backward(self, d, s=0.5):
        st = self.get_clock().now()
        dur = d / s
        while (self.get_clock().now() - st).nanoseconds / 1e9 < dur:
            self.motion_pub.publish(self.create_motion_msg(vel_x=-s))
            time.sleep(0.1)
        self.stop()
    def turn_right(self, ang, ang_s=1.0):
        st = self.get_clock().now()
        dur = abs(ang) / ang_s
        while (self.get_clock().now() - st).nanoseconds / 1e9 < dur:
            self.motion_pub.publish(self.create_motion_msg(vel_yaw=-ang_s))
            time.sleep(0.1)
        self.stop()
    def turn_left(self, ang, ang_s=1.0):
        st = self.get_clock().now()
        dur = abs(ang) / ang_s
        while (self.get_clock().now() - st).nanoseconds / 1e9 < dur:
            self.motion_pub.publish(self.create_motion_msg(vel_yaw=ang_s))
            time.sleep(0.1)
        self.stop()
    def stop(self):
        self.motion_pub.publish(self.create_motion_msg())
        time.sleep(0.5)

def main(args=None):
    rclpy.init(args=args)
    node = DogMotionControl()
    
    motion_thread = threading.Thread(target=node.execute_motion_sequence, daemon=True)
    motion_thread.start()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点被用户手动停止')
    finally:
        node.get_logger().info('正在关闭节点...')
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()