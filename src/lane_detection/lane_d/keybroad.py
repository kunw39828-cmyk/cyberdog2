#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.msg import MotionServoCmd
import cv2
import time
import numpy as np

class KeyboardControlNode(Node):
    def __init__(self):
        super().__init__('keyboard_control_node')
        self.publisher = self.create_publisher(MotionServoCmd, 'motion_servo_cmd', 10)
        

        # 初始化控制参数
        self.forward_speed = 0.0  # 前进速度
        self.turn_rate = 0.0      # 转向速度
        
        # 键盘控制状态
        self.key_states = {
            'w': False,  # 前进
            's': False,  # 后退
            'a': False,  # 左转
            'd': False,  # 右转
            'q': False,  # 退出
            'r': False,  # 加速
            'f': False,  # 减速
        }
        
        # 速度控制参数
        self.max_speed = 0.3      # 最大速度
        self.min_speed = 0.0      # 最小速度
        self.default_speed = 0.3  # 默认速度
        self.speed_increment = 0.1  # 速度增量
        self.current_speed = self.default_speed  # 当前速度
        
        # 转向控制参数
        self.max_turn_rate = 0.8  # 最大转向速度
        self.turn_increment = 0.8  # 转向增量
        
        self.get_logger().info('键盘控制节点已创建，等待接收图像数据...')
        self.get_logger().info('控制说明：')
        self.get_logger().info('W - 前进')
        self.get_logger().info('S - 后退')
        self.get_logger().info('A - 左转')
        self.get_logger().info('D - 右转')
        self.get_logger().info('R - 加速')
        self.get_logger().info('F - 减速')
        self.get_logger().info('Q - 退出')
    
    # 移除了图像回调和状态检查函数，专注于键盘控制
    
    def process_keyboard_input(self, key):
        # 处理键盘输入
        key_code = key & 0xFF
        
        # 将ASCII码转换为对应字符
        if 0 <= key_code < 256:
            key_char = chr(key_code).lower()
            
            # 更新按键状态
            if key_char in self.key_states:
                # 立即重置其他运动控制键的状态
                if key_char in ['w', 's', 'a', 'd']:
                    for k in ['w', 's', 'a', 'd']:
                        if k != key_char:
                            self.key_states[k] = False
                
                self.key_states[key_char] = True
                
                # 处理特殊按键
                if key_char == 'r':  # 加速
                    self.current_speed = min(self.max_speed, self.current_speed + self.speed_increment)
                    self.get_logger().info(f'速度增加到: {self.current_speed:.1f}')
                    self.key_states['r'] = False
                    
                elif key_char == 'f':  # 减速
                    self.current_speed = max(self.min_speed, self.current_speed - self.speed_increment)
                    self.get_logger().info(f'速度减少到: {self.current_speed:.1f}')
                    self.key_states['f'] = False
        
        # 立即更新运动参数
        self.update_motion_params()
    
    def update_motion_params(self):
        # 根据按键状态更新运动参数
        # 检查是否在转向
        is_turning = self.key_states['a'] or self.key_states['d']
        
        # 前进/后退控制（仅在不转向时生效）
        if not is_turning:
            if self.key_states['w'] and not self.key_states['s']:
                self.forward_speed = self.current_speed
            elif self.key_states['s'] and not self.key_states['w']:
                self.forward_speed = -self.current_speed  # 负值表示后退
            else:
                self.forward_speed = 0.0  # 如果同时按下或都未按下，则停止
        else:
            self.forward_speed = 0.0  # 转向时停止前进
        
        # 左右转向控制
        if self.key_states['a'] and not self.key_states['d']:
            self.turn_rate = self.max_turn_rate  # 正值表示左转
        elif self.key_states['d'] and not self.key_states['a']:
            self.turn_rate = -self.max_turn_rate  # 负值表示右转
        else:
            self.turn_rate = 0.0  # 如果同时按下或都未按下，则不转向
    
    def reset_key_state(self, key):
        # 重置按键状态（按键释放时调用）
        key_code = key & 0xFF
        
        if 0 <= key_code < 256:
            key_char = chr(key_code).lower()
            if key_char in self.key_states and key_char not in ['r', 'f']:  # r和f已在处理时重置
                self.key_states[key_char] = False
        
        # 更新运动参数
        self.update_motion_params()
    
    def keyboard_control(self):
        # 创建简单的控制窗口
        cv2.namedWindow('键盘控制', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('键盘控制', 400, 200)
        
        # 创建一个简单的显示界面
        control_panel = np.zeros((200, 400, 3), dtype=np.uint8)
        
        # 创建消息
        msg = MotionServoCmd()
        msg.motion_id = 308  # 快速行走模式
        msg.cmd_type = 1     # Data帧
        msg.cmd_source = 4    # Algo来源
        msg.value = 2         # 垂直步态
        
        self.get_logger().info('开始键盘控制模式...')
        self.get_logger().info('请在键盘控制窗口中按键操作')
        
        try:
            while not self.key_states['q']:  # 当q键未按下时循环
                # 处理ROS消息
                rclpy.spin_once(self, timeout_sec=0.1)
                
                # 创建控制面板显示当前状态
                control_panel.fill(0)  # 清空面板
                
                # 显示控制状态
                cv2.putText(control_panel, f"速度: {self.current_speed:.1f}", (10, 30), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                
                # 显示方向状态
                direction = ""
                if self.forward_speed > 0:
                    direction = "up"
                elif self.forward_speed < 0:
                    direction = "back"
                    
                turning = ""
                if self.turn_rate > 0:
                    turning = "left"
                elif self.turn_rate < 0:
                    turning = "right"
                    
                status = direction
                if turning:
                    if status:
                        status += " + " + turning
                    else:
                        status = turning
                        
                if not status:
                    status = "stop"
                
                cv2.putText(control_panel, f"状态: {status}", (10, 60), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                
                # 显示控制说明
                cv2.putText(control_panel, "W - 前进  S - 后退", (10, 100), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
                cv2.putText(control_panel, "A - 左转  D - 右转", (10, 130), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
                cv2.putText(control_panel, "R - 加速  F - 减速  Q - 退出", (10, 160), 
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
                
                # 显示控制面板
                cv2.imshow('键盘控制', control_panel)
                
                # 处理键盘事件
                key = cv2.waitKey(1)
                if key != 255 and key != -1:  # 如果有按键按下
                    key = key & 0xFF  # 获取ASCII码
                    self.process_keyboard_input(key)
                else:  # 没有按键按下时重置所有运动控制键状态
                    for k in ['w', 's', 'a', 'd']:
                        self.key_states[k] = False
                    self.update_motion_params()
                
                # 根据当前控制状态更新运动指令
                # 限制速度在合理范围内，并调整响应曲线
                actual_speed = min(max(0.2, abs(self.forward_speed)), 0.8)  # 速度限制在0.2到0.8之间

                # 优化转向响应，增大转向角度范围
                actual_turn = min(max(-1.2, self.turn_rate), 1.2)  # 转向角度限制在-1.2到1.2之间
             

                # 更新运动指令
                msg.vel_des = [actual_speed, 0.0, actual_turn]  # x=前进速度, y=0, yaw=转向速度
                msg.rpy_des = [0.0, 0.9, 0.0]  # 调整俯仰角为0.9
                msg.pos_des = [0.0, 0.0, 0.0]
                msg.acc_des = [0.0, 0.0, 0.0]
                msg.ctrl_point = [0.0, 0.0, 0.0]
                msg.foot_pose = [0.0, 0.0, 0.0]
                msg.step_height = [0.08, 0.08]  # 步高
                
                # 发送运动命令
                self.publisher.publish(msg)
                
                # 移除额外的消息发布和延时，提高响应速度
                rclpy.spin_once(self, timeout_sec=0.01)  # 使用更短的超时时间处理回调
                
        except KeyboardInterrupt:
            self.get_logger().info('收到中断信号，停止控制...')
        finally:
            # 停止机器狗
            msg.cmd_type = 2  # End帧
            msg.vel_des = [0.0, 0.0, 0.0]
            msg.rpy_des = [0.0, 0.0, 0.0]  # 完全重置所有角度
            self.publisher.publish(msg)
            cv2.destroyAllWindows()
        
        # 发送停止命令
        msg.cmd_type = 2  # End帧
        msg.vel_des = [0.0, 0.0, 0.0]  # 停止所有轴的运动
        self.publisher.publish(msg)
        
        # 确保停止命令被执行
        for _ in range(5):  # 多次发送停止命令
            self.publisher.publish(msg)
            time.sleep(0.1)
            
        self.get_logger().info('键盘控制结束！')
        cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = KeyboardControlNode()
    

    try:
        node.keyboard_control()
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()