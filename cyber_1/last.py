#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.msg import TouchStatus
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from protocol.msg import MotionServoCmd,MotionStatus
import math
import time
from msgs_lane.srv import Qrcode
import threading
import signal
from protocol.srv import AudioTextPlay
import subprocess
import time
import sys
import os
import signal

class DogMotionControl(Node):
    def __init__(self):
        super().__init__('dog_motion_control')
        self.voice_client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play')
        
        # 创建运动指令发布器
        self.motion_pub = self.create_publisher(
            MotionServoCmd, 
            'motion_servo_cmd', 
            10
        )
        self.qr1 = "A-1"
        
        self.env = os.environ.copy()
        
        # 添加所有可能的路径
        self.env["AMENT_PREFIX_PATH"] = "/opt/ros2/cyberdog/:/SDCARD/cyberdog_ws/install"
        self.env["COLCON_PREFIX_PATH"] = self.env["AMENT_PREFIX_PATH"]
        self.env["PATH"] = f"/opt/ros2/galactic/bin:{self.env['PATH']}"
        
        # 添加ROS_DISTRO
        self.env["ROS_DISTRO"] = "galactic"
        
        # 添加PYTHONPATH
        if "PYTHONPATH" in self.env:
            self.env["PYTHONPATH"] = f"/opt/ros2/galactic/lib/python3.6/site-packages:{self.env['PYTHONPATH']}"
        else:
            self.env["PYTHONPATH"] = "/opt/ros2/galactic/lib/python3.6/site-packages"
            
        # 进程管理
        self.motion_process = None
        self.is_motion_running = False
        self.touch_event = threading.Event()
        
        # 线程锁，防止并发问题
        self.voice_lock = threading.Lock()
        self.has_completed_stage9 = False #标记stage9是否完成
        self.waiting_for_touch = False #标记是否等待触摸
            

        # 创建触摸状态订阅
        self.subscription = self.create_subscription(
            TouchStatus,
            '/mi_desktop_48_b0_2d_7b_02_ee/touch_status',
            self.touch_callback,
            10
        )
        self.status_sub = self.create_subscription(
            MotionStatus,
            '/motion_status',
            self.motion_status_callback,
            10
        )
        self.current_motion_id = None  # 初始化为None
        self.motion_lock = threading.Lock()
        

        # 触摸状态标志
        self.last_touch_time = 0.0
        self.touch_cooldown = 5.0  # 触摸冷却时间（秒）

        self.get_logger().info('? 触摸状态订阅器已启动')
        
        self.is_sitting = False        # 当前是否处于“坐姿”状态
        self.is_action_in_progress = False

        self.cycle_count = 0           # 触摸成功触发次数
        self.execute_motion_sequence()
        
        self.timer = self.create_timer(2.0, self.timer_callback)
        


    def timer_callback(self):
        """定时器回调，定期打印状态"""

        self.get_logger().info(f'定时打印: 当前 motion_id 是 '+str(self.current_motion_id))



    def motion_status_callback(self, msg):
        """更新当前运动状态"""
        print(time.time())
        with self.motion_lock:
            self.current_motion_id = msg.motion_id
            # 节流日志输出，避免过于频繁
            print(self.current_motion_id)

        
    def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0):
        """创建运动指令消息"""
        msg = MotionServoCmd()
        msg.motion_id = 308  # 中速行走
        msg.value = 2        # 垂直步态
        msg.cmd_type = 1     # 运动指令
        msg.cmd_source = 2   # 来源
        
        # 设置速度
        msg.vel_des = [vel_x, vel_y, vel_yaw]
        msg.rpy_des = [0.0] * 3
        msg.pos_des = [0.0] * 3
        msg.acc_des = [0.0] * 3
        msg.ctrl_point = [0.0] * 3
        msg.foot_pose = [0.0] * 3
        msg.step_height = [0.05, 0.05]
        
        return msg
    
    def play_voice_safe(self, text, module_name='touch_status_subscriber', is_online=True):
        with self.voice_lock:
            try:
                request = AudioTextPlay.Request()
                request.module_name = module_name
                request.is_online = is_online
                request.speech.module_name = ''
                request.speech.play_id = 0
                request.text = text
    
                future = self.voice_client.call_async(request)
    
                # 异步回调，不阻塞订阅
                def callback(fut):
                    try:
                        response = fut.result()
                        if response and hasattr(response, 'status') and response.status == 0:
                            self.get_logger().info(f'语音播放成功: {text}')
                        else:
                            self.get_logger().error(f'语音播放失败: {response}')
                    except Exception as e:
                        self.get_logger().error(f'语音播放回调异常: {str(e)}')
    
                future.add_done_callback(callback)
    
            except Exception as e:
                self.get_logger().error(f'语音播放错误: {str(e)}')
    def play_voice(self, text, module_name='touch_status_subscriber', is_online=True):
        """播放语音（保持兼容性）"""
        threading.Thread(target=self.play_voice_safe, args=(text,module_name,is_online), daemon=True).start()

    def stand_up(self):
        """执行站立动作"""
        try:
            msg = MotionServoCmd()
            msg.motion_id = 304  # 站立模式的motion_id
            msg.value = 2        # 垂直步态
            msg.cmd_type = 1     # 运动指令
            msg.cmd_source = 2   # 来源
            
            # 设置所有速度为0
            msg.vel_des = [0.0] * 3
            msg.rpy_des = [0.0] * 3
            msg.pos_des = [0.0] * 3
            msg.acc_des = [0.0] * 3
            msg.ctrl_point = [0.0] * 3
            msg.foot_pose = [0.0] * 3
            msg.step_height = [0.05, 0.05]
            
            # 发布站立命令
            self.get_logger().info('Executing stand up...')
            msg = self.create_motion_msg()
            self.motion_pub.publish(msg)
            time.sleep(3)  # 等待动作完成
            self.is_sitting = False
            
            self.get_logger().info('Stand up completed')
            
        except Exception as e:
            self.get_logger().error(f'Error during stand up: {str(e)}')
        
    def move_forward(self, distance, speed=0.8):
        """向前移动指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_x=speed)
            self.motion_pub.publish(msg)
            time.sleep(0.1)  # 控制发布频率
            
        # 停止
        self.stop()
    
    def move_backward(self, distance, speed=0.5):
        """向后移动指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_x=-speed)  # 负值表示向后移动
            self.motion_pub.publish(msg)
            time.sleep(0.1)  # 控制发布频率
            
        # 停止
        self.stop()
    
    def move_left(self, distance, speed=0.3):
        """向左平移指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_y=speed)  # 正值表示向左移动
            self.motion_pub.publish(msg)
            time.sleep(0.1)  # 控制发布频率
            
        # 停止
        self.stop()

    def move_right(self, distance, speed=0.3):
        """向右平移指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_y=-speed)  # 负值表示向右移动
            self.motion_pub.publish(msg)
            time.sleep(0.1)  # 控制发布频率
            
        # 停止
        self.stop()
        
    def turn_right(self, angle, angular_speed=1.0):
        """右转指定角度（弧度）"""
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=-angular_speed)  # 负值表示右转
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        # 停止
        self.stop()


            
    def turn_left(self, angle, angular_speed=1.0):
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=angular_speed)  # 负值表示右转
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        # 停止
        self.stop()
        
    def stop(self):
        """停止运动"""
        msg = self.create_motion_msg()  # 所有速度为0
        self.motion_pub.publish(msg)
        time.sleep(0.5)  # 确保停止命令被执行
        
    
    

    
    def sit_down(self):
        """发布坐下指令 (motion_id=102)"""
        msg = MotionServoCmd()
        msg.motion_id = 102
        msg.value = 2
        msg.cmd_type = 1
        msg.cmd_source = 2
        msg.vel_des = [0.0] * 3
        msg.rpy_des = [0.0] * 3
        msg.pos_des = [0.0] * 3
        msg.acc_des = [0.0] * 3
        msg.ctrl_point = [0.0] * 3
        msg.foot_pose = [0.0] * 3
        msg.step_height = [0.05, 0.05]
        self.motion_pub.publish(msg)
        self.get_logger().info('已发布【坐下】指令')
        self.is_sitting = True
    
            
            
    def touch_callback(self, msg: TouchStatus):
        current_time = time.time()
        
        # 检查触摸冷却时间
        if current_time - self.last_touch_time < self.touch_cooldown:
            return
            
        self.last_touch_time = current_time
        self.cycle_count += 1
        self.is_action_in_progress = True

        self.get_logger().info(f'?? 第 {self.cycle_count} 次触发')
            
        self.handle_touch_event()
        
        
    def handle_touch_event(self):
        """处理触摸事件"""
        current_time = time.time()
        self.last_touch_time = current_time
        
        self.get_logger().info(' 检测到触摸事件，开始执行配送任务')
        
        # 在独立线程中执行配送序列，避免阻塞主线程
        delivery_thread = threading.Thread(target=self.execute_touch_sequence)
        delivery_thread.daemon = True
        delivery_thread.start()

    def execute_touch_sequence(self):
        """执行配送序列"""
        try:
            if self.waiting_for_touch:
                self.get_logger().info('检测到触摸，开始执行stage10')
                self.play_voice_safe('开始返回')
                self.waiting_for_touch = False
                self.stage10()
            else:
                # 普通触摸逻辑
                if self.is_sitting:
                    self.play_voice_safe('我起来了！')
                    self.stand_up()
                    self.is_sitting = False
                else:
                    self.play_voice_safe('我坐下了！')
                    self.sit_down()
                    self.is_sitting = True
            


        except Exception as e:
            self.get_logger().error(f'?? 动作执行失败: {str(e)}')
            self.play_voice_safe('动作执行出错')
        finally:
            self.is_action_in_progress = False
            self.touch_event.set()
            

      
          
    def stage9(self):
        """执行运动序列"""

        # self.move_forward(0.1)  # 0.5米
        self.stand_up()
        time.sleep(2.8)  # 等待1秒确保完全停止

        # 1. 向前走50cm
        self.get_logger().info('Moving forward 50cm...')
        self.move_forward(0.4)  # 0.5米

        time.sleep(1.0)  # 等待1秒确保完全停止

        # 2. 右转90度
        self.get_logger().info('Turning right 90 degrees...')
        self.turn_left(0.2 * math.pi)  # 90度 = π/2弧度

        time.sleep(1.0)  # 等待1秒确保完全停止

        # 3. 向前走80cm
        self.get_logger().info('Moving forward 80cm...')
        self.move_forward(1.2)  # 1.0米

        time.sleep(3.0)  # 等待1秒确保完全停止
        if self.qr1 == "A-1":
            self.play_voice("卸货区为" + "A-2")
            self.get_logger().info('执行左转序列...')
            self.turn_left(0.6 * math.pi)
            time.sleep(1.0)

            self.move_forward(1.2)
            time.sleep(0.7)

            self.turn_left(0.55 * math.pi)
            self.move_forward(1.1)
            time.sleep(1.0)
            self.sit_down()
            time.sleep(1.8)
            threading.Thread(target=self.play_voice_safe, args=("A区库位2",), daemon=True).start()


        elif self.qr1 == "A-2":
            self.play_voice("卸货区为" + "A-2")
            self.get_logger().info('执行右转序列...')
            self.turn_right(0.5 * math.pi)
            time.sleep(1.0)
            self.move_forward(0.8)
            time.sleep(0.7)

            self.turn_right(0.5 * math.pi)

            self.move_forward(0.8)
            time.sleep(0.6)
            self.sit_down()
            threading.Thread(target=self.play_voice_safe, args=("A区库位1",), daemon=True).start()

            return
    self.has_completed_stage9 = True

    def stage10(self):
        self.get_logger().info('开始执行stage10')
        
        # 确保站立
        if self.is_sitting:
            self.stand_up()
            time.sleep(2.0)
        if self.qr1 == "A-1":
            self.move_backward(0.8)
            time.sleep(0.5)
            self.turn_right(0.5 * math.pi)
            time.sleep(0.5)
            self.move_forward(0.5)
            self.turn_right(0.5 * math.pi)
            self.move_forward(1.3)
            time.sleep(0.7)

            self.turn_right(0.5 * math.pi)

            self.move_forward(0.8)
            time.sleep(0.6)
            self.sit_down()
            self.play_voice("任务已完成")


        elif self.qr1 == "A-2":
            self.move_backward(0.8)
            time.sleep(0.5)
            self.turn_left(0.5 * math.pi)
            time.sleep(0.5)
            self.move_forward(0.6)
            self.turn_right(0.5 * math.pi)
            self.move_forward(1.3)
            time.sleep(0.7)

            self.turn_right(0.5 * math.pi)

            self.move_forward(0.8)
            time.sleep(0.6)
            self.sit_down()
            self.play_voice("任务已完成")
        
        
            
          
    def execute_motion_sequence(self):
        self.stage9()
        
        # 设置等待触摸标志
        self.waiting_for_touch = True
        self.get_logger().info('stage9完成，等待触摸事件触发stage10...')
        self.play_voice_safe('配送完成，请触摸我开始返回')

        self.stage10()

            
            



def main(args=None):
    rclpy.init(args=args)
    node = DogMotionControl()
    
    try:   
        rclpy.spin_once(node)
        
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