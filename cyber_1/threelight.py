#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from protocol.msg import MotionServoCmd
import math
import time
from msgs_lane.srv import Qrcode
from protocol.srv import AudioTextPlay
import subprocess
import time
import sys
import os
import signal
import threading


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

        #while not self.voice_client.wait_for_service(timeout_sec=1.0):
         #   self.get_logger().info('服务 /mi_desktop_48_b0_2d_7b_02_ee/speech_text_play 未就绪，等待中...')
        
        self.get_logger().info('Dog motion control node started')
        
        
        self.voice_lock = threading.Lock()
        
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
        """安全的语音播放方法（线程安全）"""
        with self.voice_lock:  # 使用锁防止并发调用
            try:
                request = AudioTextPlay.Request()
                request.module_name = module_name
                request.is_online = is_online
                request.speech.module_name = ''
                request.speech.play_id = 0
                request.text = text

                # 异步调用服务
                future = self.voice_client.call_async(request)

                # 等待结果返回（使用超时）
                try:
                    rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
                    response = future.result()
                    
                    if response and hasattr(response, 'status'):
                        if response.status == 0:
                            self.get_logger().info(f' 语音播放成功: {text}')
                        else:
                            self.get_logger().error(f' 语音播放失败，状态码: {response.status}')
                    else:
                        self.get_logger().error(f' 语音播放失败，响应无效: {response}')
                        
                except Exception as e:
                    self.get_logger().error(f' 语音播放超时或失败: {str(e)}')

            except Exception as e:
                self.get_logger().error(f' 语音播放错误: {str(e)}')

    def play_voice(self, text, module_name='touch_status_subscriber', is_online=True):
        """播放语音（保持兼容性）"""
        self.play_voice_safe(text, module_name, is_online)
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
            time.sleep(2.3)  # 等待动作完成
            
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
        
    
    

    def layoff(self):
      """停止状态机"""
      ps_cmd = "ps aux | grep motion"
      result = subprocess.run(ps_cmd, shell=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
      
      # 解析输出并获取第一个进程ID
      pid_to_kill = None
      for line in result.stdout.split('\n'):
          print("------------"+line)
          if 'node:=motion_manager' in line and 'grep' not in line and line.strip():
              try:
                  pid = int(line.split()[1])
                  pid_to_kill = pid
                  self.get_logger().info(f'找到进程 PID: {pid}, 命令: {line}')
                  break  # 只获取第一个匹配的进程
              except (IndexError, ValueError) as e:
                  self.get_logger().warn(f'解析进程信息时出错: {str(e)}')
                  continue
      
      # 终止找到的进程
      if pid_to_kill is not None:
          try:
              self.get_logger().info(f'正在终止进程 PID: {pid_to_kill}')
              os.kill(pid_to_kill, signal.SIGTERM)
              time.sleep(0.5)  # 等待进程终止
              self.get_logger().info('已终止进程')
          except ProcessLookupError:
              self.get_logger().warn(f'进程 {pid_to_kill} 不存在')
          except Exception as e:
              self.get_logger().error(f'终止进程 {pid_to_kill} 时出错: {str(e)}')
      else:
          self.get_logger().info('未找到需要终止的进程')


      
          
          
          
        
    def execute_motion_sequence(self):
        """执行运动序列"""
        try:
            # self.move_forward(0.1)  # 0.5米
            self.stand_up()
            time.sleep(2.8)  # 等待1秒确保完全停止
            
            self.get_logger().info('Turning right 90 degrees...')
            self.turn_right(1.17*math.pi)  # 90度 = π/2弧度



            # 1. 向前走50cm
            self.get_logger().info('Moving forward 50cm...')
            self.move_forward(0.5)  # 0.5米
            time.sleep(0.5)  # 等待1秒确保完全停止
            

            
            for j in range(3):  # j=0,1,2
            
              self.stop()
              time.sleep(1)
            
              for i in range(5, 0, -1):
                self.play_voice(str(i))
                time.sleep(0.5)
                
              
              # 1. 向前走50cm
              self.get_logger().info('Moving forward 85cm...')
              self.move_forward(0.75)  # 0.5米
              time.sleep(0.75)  # 等待1秒确保完全停止

            

            # 3. 向前走100cm
            self.get_logger().info('Moving forward 100cm...')
            self.move_forward(1.75)  # 1.0米

            time.sleep(1.75)  # 等待1秒确保完全停止
            
            
            #############################################二维码区域
            self.get_logger().info('Turning left 90 degrees...')
            self.turn_left(0.5*math.pi)  # 90度 = π/2弧度
            
            time.sleep(5.0)  # 等待1秒确保完全停止
            
            self.move_forward(1.0)#运行120cm
            time.sleep(1.0)  # 等待1秒确保完全停止
            
            self.turn_right(0.5*math.pi)
            time.sleep(2.0)
            
            
            self.get_logger().info('Motion sequence completed!')

            
            

            self.qr_client = self.create_client(Qrcode, 'Qrcode')
            
            # 等待服务可用
            if not self.qr_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().error('QR码服务不可用')
                return

            self.get_logger().info('等待扫描QR码...')
            request = Qrcode.Request()
            future = self.qr_client.call_async(request)
            
            # 等待服务响应
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            
            if response.success:
                self.get_logger().info(f'检测到QR码: {response.content}')
                
                if response.content == 'B-1':
                    # 左转序列
                    self.get_logger().info('执行左转序列...')
                    self.turn_left(0.5*math.pi)
                    time.sleep(2.0)
                    
                    self.move_forward(1.0)
                    time.sleep(1.5)
                    
                    self.turn_right(0.5*math.pi)
                    time.sleep(2.0)
                    
                    self.move_forward(1.0)
                    time.sleep(1.5)
                    self.play_voice("到达B区库位1")

                elif response.content == 'B-2':
                # 右转序列
                    self.get_logger().info('执行右转序列...')
                    self.turn_right(0.6*math.pi)
                    time.sleep(2.0)
                
                    self.move_forward(1.0)
                    time.sleep(2.0)

                    self.turn_left(0.6*math.pi)

                    self.move_forward(1.0, 0.8)
                    time.sleep(1.0)
                    self.play_voice("到达B区库位2")
                
                else:
                    self.play_voice(f'未知的QR码内容: {response.content}')
                    # 左转序列
                    self.get_logger().info('执行左转序列...')
                    self.turn_left(0.6*math.pi)
                    time.sleep(2.0)
                    
                    self.move_forward(1.0)
                    time.sleep(1.5)
                    self.play_voice("A区库位1")

                    return
                
            else:
                #self.play_voice(response.content)
                
                self.play_voice('执行左转序列...')
                self.turn_left(0.2*math.pi)
                time.sleep(2.0)
                
                self.move_forward(2.0)
                time.sleep(2.5)
                self.play_voice("A区库位1")
                self.layoff()
                time.sleep(2.5)
                return



            
        except Exception as e:
            self.get_logger().error(f'Error during motion sequence: {str(e)}')
            self.stop()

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