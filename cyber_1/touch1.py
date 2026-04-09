#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from protocol.msg import TouchStatus, MotionServoCmd
from protocol.srv import AudioTextPlay
import threading
import time


class Touch1Control(Node):
    def __init__(self):
        super().__init__('touch1_control')

        # === 语音播放客户端 ===
        self.voice_client = self.create_client(AudioTextPlay, '/mi_desktop_48_b0_2d_7b_02_ee/speech_text_play')
        if not self.voice_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn('?? 语音服务未就绪，将跳过语音提示')

        # === 发布运动指令 ===
        self.motion_pub = self.create_publisher(MotionServoCmd, 'motion_servo_cmd', 10)

        # === 订阅触摸状态 ===
        self.create_subscription(
            TouchStatus,
            '/mi_desktop_48_b0_2d_7b_02_ee/touch_status',
            self.listener_callback,
            10
        )

        # === 状态记忆 ===
        self.is_sitting = False        # 当前是否处于“坐姿”状态
        self.is_action_in_progress = False
        self.last_touch_time = 0.0
        self.touch_cooldown = 1.0      # 防抖时间（秒）
        self.cycle_count = 0           # 触摸成功触发次数

        self.get_logger().info(' touch1.py 已启动（切换模式）')
        self.get_logger().info(' 请触摸机器人，将交替执行【坐下】和【站立】')

    def listener_callback(self, msg: TouchStatus):
        """触摸事件回调"""
        current_time = self.get_time_sec()

        # 防抖 + 动作中锁定
        if (current_time - self.last_touch_time < self.touch_cooldown or 
            self.is_action_in_progress):
            return

        self.last_touch_time = current_time
        self.cycle_count += 1
        self.is_action_in_progress = True

        self.get_logger().info(f'?? 第 {self.cycle_count} 次触发')

        # 在新线程中执行动作
        thread = threading.Thread(target=self.toggle_action, daemon=True)
        thread.start()

    def toggle_action(self):
        """交替执行坐下和站立"""
        try:
            if self.is_sitting:
                # 当前是坐姿 → 站立
                self.play_voice_safe('我起来了！')
                self.stand_up()
                self.is_sitting = False
                self.get_logger().info('? 执行：站立')
            else:
                # 当前是站姿 → 坐下
                self.play_voice_safe('我坐下了！')
                self.sit_down()
                self.is_sitting = True
                self.get_logger().info('? 执行：坐下')

        except Exception as e:
            self.get_logger().error(f'?? 动作执行失败: {str(e)}')
            self.play_voice_safe('动作执行出错')
        finally:
            self.is_action_in_progress = False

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
        self.get_logger().info('?? 已发布【坐下】指令')   
        
    def stand_up(self):
        """发布站立指令 (motion_id=304)"""
        msg = MotionServoCmd()
        msg.motion_id = 304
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
        self.get_logger().info('?? 已发布【站立】指令')
        

    def play_voice_safe(self, text):
        """安全异步播放语音"""
        def call_service():
            try:
                if not self.voice_client.service_is_ready():
                    return
                request = AudioTextPlay.Request()
                request.module_name = 'touch1'
                request.is_online = True
                request.text = text
                self.voice_client.call_async(request)
            except Exception as e:
                self.get_logger().debug(f'?? 语音播放失败: {str(e)}')

        threading.Thread(target=call_service, daemon=True).start()

    def get_time_sec(self):
        """获取当前时间（秒）"""
        now = self.get_clock().now().seconds_nanoseconds()
        return now[0] + now[1] / 1e9


def main(args=None):
    rclpy.init(args=args)
    node = Touch1Control()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('?? touch1.py 已退出')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()