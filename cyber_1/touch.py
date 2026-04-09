#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.msg import TouchStatus
from protocol.srv import AudioTextPlay
from protocol.msg import MotionServoCmd
import time
import os
import subprocess
import threading
import signal

class TouchStatusSubscriber(Node):
    def __init__(self):
        super().__init__('touch_status_subscriber')

        # 创建语音播放服务客户端
        self.voice_client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play')

        # 创建运动指令发布器 - 使用与DogMotionControl相同的话题名
        self.motion_pub = self.create_publisher(
            MotionServoCmd, 
            'motion_servo_cmd', 
            10
        )

        # 等待服务可用
        #while not self.voice_client.wait_for_service(timeout_sec=1.0):
         #   self.get_logger().info('服务 /mi_desktop_48_b0_2d_7b_02_ee/speech_text_play 未就绪，等待中...')
            
        # 设置ROS2环境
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
        
        # 线程锁，防止并发问题
        self.voice_lock = threading.Lock()
            
        # 1. 启动 motion_manager 和激活状态机（使用launch文件）
        self.get_logger().info('启动 motion_manager 和激活状态机...')
        if not self.start_motion_manager_with_launch():
            self.get_logger().error('? motion_manager启动失败，程序退出')
            return

        # 创建触摸状态订阅
        self.subscription = self.create_subscription(
            TouchStatus,
            '/mi_desktop_48_b0_2d_7b_02_ee/touch_status',
            self.listener_callback,
            10
        )

        # 触摸状态标志
        self.is_touched = False
        self.last_touch_time = 0.0
        self.touch_cooldown = 5.0  # 触摸冷却时间（秒）

        self.get_logger().info('? 触摸状态订阅器已启动')

    def start_motion_manager_with_launch(self):
        """使用launch文件启动motion_manager和激活状态机"""
        try:
            if self.is_motion_running:
                self.get_logger().info('motion_manager已在运行中')
                return True
            
            self.get_logger().info('正在使用launch文件启动motion_manager和激活状态机...')
            
            # 启动launch文件（一次性调用，包含motion_manager启动和状态机激活）
            self.motion_process = subprocess.Popen(
                ["ros2", "launch", "lane_detection", "startFSM.launch.py"],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                env=self.env,
                universal_newlines=True
            )
            
            # 等待一下确保进程启动
            time.sleep(3.0)  # 增加等待时间
            
            # 检查进程是否还在运行
            if self.motion_process.poll() is None:
                self.is_motion_running = True
                self.get_logger().info(f' motion_manager和状态机启动成功，PID: {self.motion_process.pid}')
                return True
            else:
                stdout, stderr = self.motion_process.communicate()
                self.get_logger().error(f' motion_manager和状态机启动失败')
                self.get_logger().error(f'标准输出: {stdout}')
                self.get_logger().error(f'标准错误: {stderr}')
                return False
                
        except Exception as e:
            self.get_logger().error(f' 启动motion_manager和状态机时出错: {str(e)}')
            return False

    def listener_callback(self, msg: TouchStatus):
        current_time = time.time()
        
        # 检查触摸冷却时间
        if current_time - self.last_touch_time < self.touch_cooldown:
            return
            
        self.handle_touch_event()
        
    def handle_touch_event(self):
        """处理触摸事件"""
        current_time = time.time()
        self.last_touch_time = current_time
        self.is_touched = True
        
        self.get_logger().info(' 检测到触摸事件，开始执行配送任务')
        
        # 在独立线程中播放触摸提示语音，避免阻塞主线程
        voice_thread = threading.Thread(target=self.play_voice_safe, args=("呀，主人摸到我了，开始配送货物",))
        voice_thread.daemon = True
        voice_thread.start()
        
        # 在独立线程中执行配送序列，避免阻塞主线程
        delivery_thread = threading.Thread(target=self.execute_delivery_sequence)
        delivery_thread.daemon = True
        delivery_thread.start()

    def execute_delivery_sequence(self):
        """执行配送序列"""
        try:
            self.get_logger().info(' 开始执行配送序列')
            
            # 1. 等待状态机完全激活（增加等待时间）
            self.get_logger().info(' 等待状态机完全激活...')
            time.sleep(8.0)  # 增加等待时间，确保状态机完全激活
            
            # 2. 开始走路
            self.get_logger().info(' 开始站立...')
            self.stand_up()
            time.sleep(5.0)  # 走路5秒
            
            self.get_logger().info(' 开始走路...')

            time.sleep(5.0)  # 走路5秒
            self.start_walking()            
            # 3. 停止走路
            self.get_logger().info(' 停止走路...')
            self.stop_walking()
            
            # 4. 播放完成提示
            self.get_logger().info(' 播放完成提示...')
            # 在独立线程中播放完成提示语音
            voice_thread = threading.Thread(target=self.play_voice_safe, args=("配送任务完成",))
            voice_thread.daemon = True
            voice_thread.start()
            
            self.get_logger().info(' 配送序列执行完成')
            
        except Exception as e:
            self.get_logger().error(f' 执行配送序列时出错: {str(e)}')
            # 在独立线程中播放错误提示语音
            voice_thread = threading.Thread(target=self.play_voice_safe, args=("配送任务执行出错",))
            voice_thread.daemon = True
            voice_thread.start()

    def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0):
        """创建运动指令消息 - 使用与DogMotionControl相同的方法"""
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

    def start_walking(self):
        """开始走路 - 使用与DogMotionControl相同的方法"""
        try:
            self.get_logger().info(' 开始创建走路运动指令...')
            
            # 检查发布器是否可用
            if self.motion_pub is None:
                self.get_logger().error(' 运动指令发布器未初始化')
                return
            
            # 使用与DogMotionControl相同的方法创建消息
            msg = self.create_motion_msg(vel_x=0.8)  # 前进速度0.8 m/s
            
            self.get_logger().info(' 消息创建成功')
            self.get_logger().info(f' 消息内容: motion_id={msg.motion_id}, vel_des={msg.vel_des}')
            
            # 发布走路命令
            self.motion_pub.publish(msg)
            self.get_logger().info(' 走路命令已发布到话题')
            
            # 检查话题是否有订阅者
            self.get_logger().info(f' 话题订阅者数量: {self.motion_pub.get_subscription_count()}')
            
        except Exception as e:
            self.get_logger().error(f' 开始走路时出错: {str(e)}')
            import traceback
            self.get_logger().error(f'详细错误信息: {traceback.format_exc()}')
            
    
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

    def stop_walking(self):
        """停止走路 - 使用与DogMotionControl相同的方法"""
        try:
            self.get_logger().info(' 开始创建停止运动指令...')
            
            # 检查发布器是否可用
            if self.motion_pub is None:
                self.get_logger().error(' 运动指令发布器未初始化')
                return
            
            # 使用与DogMotionControl相同的方法创建停止消息
            msg = self.create_motion_msg()  # 所有速度为0
            
            # 发布停止命令
            self.motion_pub.publish(msg)
            self.get_logger().info(' 停止命令已发布')
            
            # 等待一下确保停止命令被执行
            time.sleep(0.5)
            
        except Exception as e:
            self.get_logger().error(f' 停止走路时出错: {str(e)}')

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

    def stop_motion_process(self):
        """停止motion进程"""
        try:
            if self.motion_process and self.is_motion_running:
                self.get_logger().info('正在停止motion进程...')
                
                # 尝试优雅停止
                self.motion_process.terminate()
                
                # 等待进程结束
                try:
                    self.motion_process.wait(timeout=5.0)
                    self.get_logger().info(' motion进程已停止')
                except subprocess.TimeoutExpired:
                    # 强制杀死进程
                    self.motion_process.kill()
                    self.get_logger().info(' motion进程被强制停止')
                
                self.is_motion_running = False
                return True
            else:
                self.get_logger().info('motion进程未运行')
                return True
                
        except Exception as e:
            self.get_logger().error(f' 停止motion进程时出错: {str(e)}')
            return False

def main(args=None):
    rclpy.init(args=args)
    node = TouchStatusSubscriber()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(' 触摸状态订阅器被用户中断')
    except Exception as e:
        node.get_logger().error(f' 触摸状态订阅器出错: {str(e)}')
    finally:
        # 停止motion进程
        node.stop_motion_process()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
