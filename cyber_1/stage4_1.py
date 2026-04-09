import rclpy
from rclpy.node import Node
from protocol.msg import MotionServoCmd
import math
from math import atan2, asin, degrees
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
        self.voice_client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_03_1e/speech_text_play')
        self.arrow_client = self.create_client(ArrowDetection, 'arrowdetection')
        
        self.motion_pub = self.create_publisher(MotionServoCmd, '/motion_servo_cmd', 10)

        self.voice_lock = threading.Lock()

        self.arrow_direction = "right"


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

    #检测到箭头后转弯
    def execute_motion_sequence(self):
        self.stand_up()
        time.sleep(1.5)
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


def main(args=None):
    rclpy.init(args=args)
    node = DogMotionControl()
    
    try:
        # 等待一下确保节点完全初始化
        time.sleep(1.0)
        
        # 执行运动序列
        node.execute_motion_sequence()
        
    except KeyboardInterrupt:
        node.get_logger().info('Node stopped by user')
    except Exception as e:
        node.get_logger().error(f'Unexpected error: {str(e)}')
    finally:
        # 确保机器狗停止
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()