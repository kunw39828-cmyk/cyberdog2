#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from protocol.srv import GestureActionControl
from protocol.msg import GestureActionResult
from protocol.msg import MotionServoCmd
from protocol.srv import AudioTextPlay
import time
import math
import threading

class GestureActionController(Node):
    def __init__(self):
        super().__init__('gesture_action_controller')
        
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 创建手势动作控制服务客户端
        self.gesture_service_client = self.create_client(
            GestureActionControl,
            '/mi_desktop_48_b0_2d_7b_02_ee/gesture_action_control'
        )
        
        # 创建手势识别结果订阅器
        self.gesture_sub = self.create_subscription(
            GestureActionResult,
            '/mi_desktop_48_b0_2d_7b_02_ee/gesture_action_msg',  
            self.gesture_callback,
            qos_profile
            
        )
        
        # 创建运动指令发布器
        self.motion_pub = self.create_publisher(
            MotionServoCmd, 
            'motion_servo_cmd', 
            10
        )
        
        # 创建语音服务客户端
        self.voice_client = self.create_client(
            AudioTextPlay, 
            '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play'
        )
        
        # 等待服务可用
        while not self.gesture_service_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('手势动作控制服务未就绪，等待中...')
        
        while not self.voice_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('语音服务未就绪，等待中...')
        
        # 手势状态
        self.last_gesture_cls = None
        self.gesture_cooldown = 3.0  # 手势冷却时间（秒）
        self.last_gesture_time = 0.0
        self.is_gesture_algo_running = False
        
        # 运动状态
        self.is_moving = False
        
        # 手势名称映射
        self.gesture_names = {
            0: "OK手势",
            1: "快速后退",
            2: "快速前进",
            3: "停止左转",
            4: "停止右转",
            5: "大拇指朝上",
            6: "嘘声手势",
            7: "握拳",
            8: "手掌变握拳",
            9: "无效手势"
        }
        
        self.get_logger().info('手势动作控制器已启动')
        self.play_voice("手势动作控制器已就绪")
        
        # 自动启动手势识别算法
        self.start_gesture_algorithm()
    
    def start_gesture_algorithm(self, timeout=60):
        """启动手势识别算法"""
        try:
            request = GestureActionControl.Request()
            request.command = GestureActionControl.START_ALGO
            request.timeout = timeout
            
            self.get_logger().info(f'正在启动手势识别算法，超时时间: {timeout}秒')
            self.play_voice("正在启动手势识别算法")
            
            future = self.gesture_service_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            if response.code == GestureActionControl.RESULT_SUCCESS:
                self.is_gesture_algo_running = True
                self.get_logger().info('手势识别算法启动成功')
                self.play_voice("手势识别算法启动成功")
            elif response.code == GestureActionControl.RESULT_BUSY:
                self.get_logger().info('手势识别算法已在运行中')
                self.play_voice("手势识别算法已在运行中")
                self.is_gesture_algo_running = True
            else:
                self.get_logger().error(f'启动手势识别算法失败，错误码: {response.code}')
                self.play_voice("启动手势识别算法失败")
                
        except Exception as e:
            self.get_logger().error(f'启动手势识别算法时出错: {str(e)}')
            self.play_voice("启动手势识别算法时出错")
    
    def stop_gesture_algorithm(self):
        """停止手势识别算法"""
        try:
            request = GestureActionControl.Request()
            request.command = GestureActionControl.STOP_ALGO
            request.timeout = 0
            
            self.get_logger().info('正在停止手势识别算法')
            self.play_voice("正在停止手势识别算法")
            
            future = self.gesture_service_client.call_async(request)
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            if response.code == GestureActionControl.RESULT_SUCCESS:
                self.is_gesture_algo_running = False
                self.get_logger().info('手势识别算法停止成功')
                self.play_voice("手势识别算法停止成功")
            elif response.code == GestureActionControl.RESULT_BUSY:
                self.get_logger().info('手势识别算法已在停止中')
                self.play_voice("手势识别算法已在停止中")
            else:
                self.get_logger().error(f'停止手势识别算法失败，错误码: {response.code}')
                self.play_voice("停止手势识别算法失败")
                
        except Exception as e:
            self.get_logger().error(f'停止手势识别算法时出错: {str(e)}')
            self.play_voice("停止手势识别算法时出错")
    
    def restart_gesture_algorithm(self, timeout=60):
        """重启手势识别算法"""
        self.get_logger().info('正在重启手势识别算法')
        self.play_voice("正在重启手势识别算法")
        
        # 先停止
        self.stop_gesture_algorithm()
        time.sleep(2.0)  # 等待停止完成
        
        # 再启动
        self.start_gesture_algorithm(timeout)
    
    def gesture_callback(self, msg):
        """手势识别结果回调函数"""
        if not self.is_gesture_algo_running:
            self.get_logger().info('手势识别算法未运行，忽略手势消息')
            return
        
        current_time = time.time()
        
        # 检查冷却时间
        if current_time - self.last_gesture_time < self.gesture_cooldown:
            return
        
        gesture_cls = msg.cls
        confidence = msg.confidence if hasattr(msg, 'confidence') else 1.0
        
        # 检查置信度
        if confidence < 0.7:  # 置信度阈值
            self.get_logger().info(f'手势置信度过低: {confidence:.2f}，忽略')
            return
        
        self.get_logger().info(f'检测到手势: {self.gesture_names.get(gesture_cls, f"未知手势({gesture_cls})")} (置信度: {confidence:.2f})')
        
        # 避免重复处理相同手势
        if gesture_cls == self.last_gesture_cls:
            return
        
        self.last_gesture_cls = gesture_cls
        self.last_gesture_time = current_time
        
        # 处理不同手势
        if gesture_cls == GestureActionResult.GESTURE_FAST_FORWARD:
            # 快速前进手势
            self.handle_fast_forward_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_FAST_BACKWARD:
            # 快速后退手势
            self.handle_fast_backward_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_STOP_LEFT:
            # 停止左转手势
            self.handle_stop_left_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_STOP_RIGHT:
            # 停止右转手势
            self.handle_stop_right_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_THUMBS_UP:
            # 大拇指朝上手势
            self.handle_thumbs_up_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_FIST:
            # 握拳手势
            self.handle_fist_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_PALM2FIST:
            # 手掌变握拳手势
            self.handle_palm2fist_gesture()
        elif gesture_cls == GestureActionResult.GESTURE_SHHH:
            # 嘘声手势
            self.handle_shhh_gesture()
    
    def handle_fast_forward_gesture(self):
        """处理快速前进手势"""
        self.get_logger().info('检测到快速前进手势，开始前进')
        self.play_voice("检测到前进手势，开始前进")
        
        thread = threading.Thread(target=self.execute_forward_sequence)
        thread.start()
    
    def execute_forward_sequence(self):
        """执行前进序列"""
        try:
            # 1. 起身
            self.get_logger().info('正在起身...')
            self.stand_up()
            time.sleep(2.5)
            
            # 2. 前进
            self.get_logger().info('开始前进...')
            self.move_forward(1.5, speed=1.0)  # 前进1.5米，速度1.0
            time.sleep(2.0)
            
            # 3. 停止
            self.stop()
            self.play_voice("前进完成")
            
        except Exception as e:
            self.get_logger().error(f'执行前进序列时出错: {str(e)}')
            self.play_voice("运动执行出错")
    
    def handle_fast_backward_gesture(self):
        """处理快速后退手势"""
        self.get_logger().info('检测到快速后退手势，开始后退')
        self.play_voice("检测到后退手势，开始后退")
        
        thread = threading.Thread(target=self.execute_backward_sequence)
        thread.start()
    
    def execute_backward_sequence(self):
        """执行后退序列"""
        try:
            # 1. 起身
            self.get_logger().info('正在起身...')
            self.stand_up()
            time.sleep(2.5)
            
            # 2. 后退
            self.get_logger().info('开始后退...')
            self.move_backward(1.0, speed=0.8)
            time.sleep(2.0)
            
            # 3. 停止
            self.stop()
            self.play_voice("后退完成")
            
        except Exception as e:
            self.get_logger().error(f'执行后退序列时出错: {str(e)}')
            self.play_voice("运动执行出错")
    
    def handle_stop_left_gesture(self):
        """处理停止左转手势"""
        self.get_logger().info('检测到停止左转手势，开始左转')
        self.play_voice("检测到左转手势，开始左转")
        
        thread = threading.Thread(target=self.turn_left_sequence)
        thread.start()
    
    def turn_left_sequence(self):
        """左转序列"""
        try:
            self.turn_left(0.5 * math.pi)  # 左转90度
            time.sleep(2.0)
            self.stop()
            self.play_voice("左转完成")
        except Exception as e:
            self.get_logger().error(f'左转时出错: {str(e)}')
    
    def handle_stop_right_gesture(self):
        """处理停止右转手势"""
        self.get_logger().info('检测到停止右转手势，开始右转')
        self.play_voice("检测到右转手势，开始右转")
        
        thread = threading.Thread(target=self.turn_right_sequence)
        thread.start()
    
    def turn_right_sequence(self):
        """右转序列"""
        try:
            self.turn_right(0.5 * math.pi)  # 右转90度
            time.sleep(2.0)
            self.stop()
            self.play_voice("右转完成")
        except Exception as e:
            self.get_logger().error(f'右转时出错: {str(e)}')
    
    def handle_thumbs_up_gesture(self):
        """处理大拇指朝上手势"""
        self.get_logger().info('检测到大拇指朝上，开始跳跃')
        self.play_voice("检测到大拇指朝上，开始跳跃")
        
        thread = threading.Thread(target=self.jump_sequence)
        thread.start()
    
    def jump_sequence(self):
        """跳跃序列"""
        try:
            self.jump_forward()
            time.sleep(3.0)
            self.stop()
            self.play_voice("跳跃完成")
        except Exception as e:
            self.get_logger().error(f'跳跃时出错: {str(e)}')
    
    def handle_fist_gesture(self):
        """处理握拳手势"""
        self.get_logger().info('检测到握拳手势，开始蹲下')
        self.play_voice("检测到握拳手势，开始蹲下")
        
        thread = threading.Thread(target=self.squat_sequence)
        thread.start()
    
    def squat_sequence(self):
        """蹲下序列"""
        try:
            self.squat()
            time.sleep(2.0)
            self.play_voice("蹲下完成")
        except Exception as e:
            self.get_logger().error(f'蹲下时出错: {str(e)}')
    
    def handle_palm2fist_gesture(self):
        """处理手掌变握拳手势"""
        self.get_logger().info('检测到手掌变握拳手势，执行特殊动作')
        self.play_voice("检测到手掌变握拳手势，执行特殊动作")
        
        thread = threading.Thread(target=self.special_sequence)
        thread.start()
    
    def special_sequence(self):
        """特殊动作序列"""
        try:
            # 1. 蹲下
            self.squat()
            time.sleep(1.0)
            
            # 2. 起身
            self.stand_up()
            time.sleep(1.0)
            
            # 3. 跳跃
            self.jump_forward()
            time.sleep(2.0)
            
            # 4. 停止
            self.stop()
            self.play_voice("特殊动作完成")
            
        except Exception as e:
            self.get_logger().error(f'执行特殊动作时出错: {str(e)}')
    
    def handle_shhh_gesture(self):
        """处理嘘声手势"""
        self.get_logger().info('检测到嘘声手势，停止所有运动')
        self.play_voice("检测到嘘声手势，停止所有运动")
        self.stop()
    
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
        msg.step_height = [0.06, 0.06]
        
        return msg
    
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
            self.motion_pub.publish(msg)
            time.sleep(2.3)  # 等待动作完成
            
        except Exception as e:
            self.get_logger().error(f'站立时出错: {str(e)}')
    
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
    
    def move_backward(self, distance, speed=0.8):
        """向后移动指定距离"""
        start_time = self.get_clock().now()
        duration = distance / speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_x=-speed)
            self.motion_pub.publish(msg)
            time.sleep(0.1)  # 控制发布频率
            
        # 停止
        self.stop()
    
    def turn_left(self, angle, angular_speed=1.0):
        """左转指定角度（弧度）"""
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=angular_speed)
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        # 停止
        self.stop()
    
    def turn_right(self, angle, angular_speed=1.0):
        """右转指定角度（弧度）"""
        start_time = self.get_clock().now()
        duration = abs(angle) / angular_speed
        
        while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
            msg = self.create_motion_msg(vel_yaw=-angular_speed)
            self.motion_pub.publish(msg)
            time.sleep(0.1)
            
        # 停止
        self.stop()
    
    def jump_forward(self):
        """执行向前跳跃动作"""
        try:
            # 创建跳跃命令
            msg = MotionServoCmd()
            msg.motion_id = 132  # 3D跳跃前跳60cm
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
            msg.step_height = [0.01, 0.01]
            
            # 记录开始时间
            start_time = self.get_clock().now()
            duration = 2.0  # 跳跃动作持续时间
            
            # 发布跳跃命令
            while (self.get_clock().now() - start_time).nanoseconds / 1e9 < duration:
                self.motion_pub.publish(msg)
                time.sleep(0.1)  # 控制发布频率
                
        except Exception as e:
            self.get_logger().error(f'跳跃时出错: {str(e)}')
    
    def squat(self):
        """执行蹲下动作"""
        try:
            msg = MotionServoCmd()
            msg.motion_id = 305  # 蹲下模式的motion_id（根据实际情况调整）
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
            msg.step_height = [0.03, 0.03]
            
            # 发布蹲下命令
            self.motion_pub.publish(msg)
            time.sleep(2.0)  # 等待动作完成
            
        except Exception as e:
            self.get_logger().error(f'蹲下时出错: {str(e)}')
    
    def stop(self):
        """停止运动"""
        msg = self.create_motion_msg()  # 所有速度为0
        self.motion_pub.publish(msg)
        time.sleep(0.5)  # 确保停止命令被执行
    
    def play_voice(self, text, module_name='gesture_action_controller', is_online=True):
        """播放语音"""
        try:
            request = AudioTextPlay.Request()
            request.module_name = module_name
            request.is_online = is_online
            request.speech.module_name = ''
            request.speech.play_id = 0
            request.text = text

            # 异步调用服务
            future = self.voice_client.call_async(request)
            
            # 等待结果返回
            rclpy.spin_until_future_complete(self, future)
            response = future.result()
            
            if response.status == 0:
                self.get_logger().info(f'语音播放成功: {text}')
            else:
                self.get_logger().error(f'语音播放失败，状态码: {response.status}')
                
        except Exception as e:
            self.get_logger().error(f'语音播放错误: {str(e)}')
    
    def get_gesture_algorithm_status(self):
        """获取手势识别算法状态"""
        return self.is_gesture_algo_running

def main(args=None):
    rclpy.init(args=args)
    node = GestureActionController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('手势动作控制器被用户中断')
        node.play_voice("手势动作控制器已停止")
        
        # 停止手势识别算法
        node.stop_gesture_algorithm()
        
    except Exception as e:
        node.get_logger().error(f'手势动作控制器出错: {str(e)}')
        node.play_voice("手势动作控制器出现错误")
        
        # 停止手势识别算法
        node.stop_gesture_algorithm()
        
    finally:
        # 确保机器狗停止
        node.stop()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
