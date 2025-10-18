# import rclpy
# from rclpy.node import Node
# from protocol.msg import MotionServoCmd
# import time

# class DogControl(Node):

#     def __init__(self):
#         super().__init__('dog_control')
#         self.publisher_ = self.create_publisher(MotionServoCmd, 'motion_servo_cmd', 10)
#         self.timer = self.create_timer(0.1, self.send_command)
#         self.get_logger().info('DogControl node has been started.')

#     def send_command(self):
#         msg = MotionServoCmd()
#         msg.motion_id = 308  # 快速行走
#         msg.value = 2        # 快速步态
#         msg.cmd_type = 1
#         msg.cmd_source = 3

#         msg.vel_des = [0.5, 0.0, 0.0]   # x方向速度2.0 m/s
#         msg.rpy_des = [0.0, 0.0, 0.0]
#         msg.pos_des = [0.0, 0.0, 0.0]
#         msg.acc_des = [0.0, 0.0, 0.0]
#         msg.ctrl_point = [0.0, 0.0, 0.0]
#         msg.foot_pose = [0.0, 0.0, 0.0]
#         msg.step_height = [0.2, 0.2]     # 抬腿高度设置为0.2m


#         self.publisher_.publish(msg)
#         self.get_logger().info('Publishing dog control command')

# def main(args=None):
#     rclpy.init(args=args)
#     node = DogControl()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()






# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# from protocol.msg import MotionServoCmd
# import math
# import time

# class DogNavigationControl(Node):
#     def __init__(self):
#         super().__init__('dog_navigation_control')
        
#         # 创建订阅者，订阅导航系统的cmd_vel
#         self.subscription = self.create_subscription(
#             Twist,
#             '/cmd_vel',
#             self.cmd_vel_callback,
#             10)
        
#         # 创建发布者，发布机器狗控制命令
#         self.publisher_ = self.create_publisher(
#             MotionServoCmd,
#             'motion_servo_cmd',
#             10)
        
#         # 创建定时器，定期发送控制命令
#         self.timer = self.create_timer(0.02, self.send_command)  # 50Hz
        
#         # 存储当前速度命令
#         self.current_vel = [0.0, 0.0, 0.0]  # [x, y, theta]
        
#         # 添加参数
#         self.declare_parameter('max_linear_velocity', 0.26)
#         self.declare_parameter('max_angular_velocity', 1.15)
#         self.declare_parameter('base_step_height', 0.2)
#         self.declare_parameter('control_frequency', 50.0)
        
#         self.get_logger().info('DogNavigationControl node has been started.')

#     def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0):
#         """创建运动指令消息"""
#         msg = MotionServoCmd()
#         msg.motion_id = 308  # 中速行走
#         msg.value = 2        # 垂直步态
#         msg.cmd_type = 1     # 运动指令
#         msg.cmd_source = 2   # 来源
        
#         # 设置速度
#         msg.vel_des = [vel_x, vel_y, vel_yaw]  # 直接将角速度赋值给vel_yaw
#         msg.rpy_des = [0.0] * 3
#         msg.pos_des = [0.0] * 3
#         msg.acc_des = [0.0] * 3
#         msg.ctrl_point = [0.0] * 3
#         msg.foot_pose = [0.0] * 3
        
#         # 设置步高（根据速度调整）
#         base_step_height = 0.2
#         speed_factor = math.sqrt(vel_x**2 + vel_y**2)
#         adjusted_step_height = base_step_height * (1.0 + 0.5 * speed_factor)
#         msg.step_height = [adjusted_step_height, adjusted_step_height]
        
#         return msg

#     def cmd_vel_callback(self, msg):
#         """处理导航系统发送的速度命令"""
#         # 获取参数
#         max_linear_velocity = self.get_parameter('max_linear_velocity').value
#         max_angular_velocity = self.get_parameter('max_angular_velocity').value
        
#         # 限制速度范围
#         self.current_vel[0] = max(min(msg.linear.x, max_linear_velocity), -max_linear_velocity)
#         self.current_vel[1] = max(min(msg.linear.y, max_linear_velocity), -max_linear_velocity)
#         self.current_vel[2] = max(min(msg.angular.z, max_angular_velocity), -max_angular_velocity)
        
#         # 只在速度变化时打印日志
#         if abs(msg.linear.x - self.current_vel[0]) > 0.01 or \
#            abs(msg.linear.y - self.current_vel[1]) > 0.01 or \
#            abs(msg.angular.z - self.current_vel[2]) > 0.01:
#             self.get_logger().info(
#                 f'速度命令更新: 线速度x={self.current_vel[0]:.2f}, '
#                 f'线速度y={self.current_vel[1]:.2f}, '
#                 f'角速度={self.current_vel[2]:.2f}')

#     def send_command(self):
#         """发送机器狗控制命令"""
#         msg = self.create_motion_msg(
#             vel_x=self.current_vel[0],
#             vel_y=self.current_vel[1],
#             vel_yaw=self.current_vel[2]  # 直接使用角速度
#         )
        
#         # 发布控制命令
#         self.publisher_.publish(msg)

# def main(args=None):
#     rclpy.init(args=args)
#     node = DogNavigationControl()
#     rclpy.spin(node)
#     node.destroy_node()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()



import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from protocol.msg import MotionServoCmd
import math
import time
import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import numpy as np
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

class DogNavigationControl(Node):
    def __init__(self):
        super().__init__('dog_navigation_control')
        
        # 创建订阅者，订阅导航系统的cmd_vel
        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10)
        
        # 创建发布者，发布机器狗控制命令
        self.publisher_ = self.create_publisher(
            MotionServoCmd,
            'motion_servo_cmd',
            10)

        # 创建图像QoS配置
        image_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 创建定时器，定期发送控制命令
        self.timer = self.create_timer(0.05, self.send_command)  # 20Hz
        
        # 存储当前速度命令
        self.current_vel = [0.0, 0.0, 0.0]  # [x, y, theta]
        self.current_rpy = [0.0, 0.0, 0.0]  # [roll, pitch, yaw]

                
        # 图像处理相关
        self.bridge = CvBridge()
        self.image_msg = None
        
        # 添加参数
        self.declare_parameter('max_linear_velocity', 0.3)      # 最大线速度
        self.declare_parameter('normal_angular_velocity', 0.56)   # 正常情况下的角速度系数
        self.declare_parameter('high_angular_velocity', 0.7)     # 大角度转弯时的角速度
        self.declare_parameter('angular_threshold', 0.35)        # 角速度阈值
        self.declare_parameter('turn_speed_factor', 0.65)         # 转弯时的线速度缩放因子
        self.declare_parameter('rpy_factor', 1.2)                # rpy角度比例因子
        self.declare_parameter('base_step_height', 0.2)          # 基础步高
        self.declare_parameter('control_frequency', 20.0)        # 控制频率
        self.declare_parameter('min_linear_velocity', 0.2)       # 最小线速度
        
        self.get_logger().info('DogNavigationControl node has been started.')



    def create_motion_msg(self, vel_x=0.0, vel_y=0.0, vel_yaw=0.0, rpy=0.0):
        """创建运动指令消息"""
        msg = MotionServoCmd()
        msg.motion_id = 308  # 中速行走
        msg.value = 2        # 垂直步态
        msg.cmd_type = 1     # 运动指令
        msg.cmd_source = 2   # 来源
        
        # 设置速度
        msg.vel_des = [vel_x, vel_y, vel_yaw]
        msg.rpy_des = [0.0, 0.0, rpy]  # 使用当前的rpy值
        msg.pos_des = [0.0] * 3
        msg.acc_des = [0.0] * 3
        msg.ctrl_point = [0.0] * 3
        msg.foot_pose = [0.0] * 3
        
        # 设置步高（根据速度调整）
        base_step_height = self.get_parameter('base_step_height').value
        speed_factor = math.sqrt(vel_x**2 + vel_y**2)
        adjusted_step_height = base_step_height * (1.0 + 0.5 * speed_factor)
        msg.step_height = [adjusted_step_height, adjusted_step_height]
        
        return msg

    def cmd_vel_callback(self, msg):
        """处理导航系统发送的速度命令"""
        # 获取参数
        max_linear_velocity = self.get_parameter('max_linear_velocity').value
        normal_angular_velocity = self.get_parameter('normal_angular_velocity').value
        high_angular_velocity = self.get_parameter('high_angular_velocity').value
        angular_threshold = self.get_parameter('angular_threshold').value
        rpy_factor = self.get_parameter('rpy_factor').value
        turn_speed_factor = self.get_parameter('turn_speed_factor').value
        min_linear_velocity = self.get_parameter('min_linear_velocity').value
        
        # 根据角速度大小选择不同的限制值
        if abs(msg.angular.z) > angular_threshold:
            # 大角度转弯，使用较大的角速度限制，降低线速度
            self.current_vel[0] = max(min(msg.linear.x * turn_speed_factor, max_linear_velocity), -max_linear_velocity)
            self.current_vel[1] = 0.0  # y方向速度设为0
            self.current_vel[2] = high_angular_velocity if msg.angular.z > 0 else -high_angular_velocity
            
            # 根据角速度设置rpy角度
            if msg.angular.z > 0:  # 左转
                self.current_rpy[2] = min(msg.angular.z * rpy_factor, 0.4)  # 限制在0.4以内
            else:  # 右转
                self.current_rpy[2] = max(msg.angular.z * rpy_factor, -0.4)  # 限制在-0.4以内
                
            angular_mode = "大角度转弯"
        else:
            # 正常情况，使用较小的角速度限制，保持正常线速度


            self.current_vel[0] = max(min(msg.linear.x, max_linear_velocity), -max_linear_velocity)
            self.current_vel[1] = max(min(msg.linear.y, max_linear_velocity), -max_linear_velocity)
            self.current_vel[2] = msg.angular.z * normal_angular_velocity
            self.current_rpy[2] = 0.0  # 正常情况rpy角度为0
            angular_mode = "正常转弯"
            # if self.current_vel[0] == 0.0:
            #     self.current_vel[0] = 0.2

        # # 零速度保护
        # if abs(self.current_vel[0]) < 0.01 and abs(self.current_vel[1]) < 0.01:
        #     self.current_vel[0] = min_linear_velocity if msg.linear.x >= 0 else -min_linear_velocity
        
        # 只在速度变化时打印日志
        # if abs(msg.linear.x - self.current_vel[0]) > 0.01 or \
        #    abs(msg.linear.y - self.current_vel[1]) > 0.01 or \
        #    abs(msg.angular.z - self.current_vel[2]) > 0.01:
        #     self.get_logger().info(
        #         f'速度命令更新: 线速度x={self.current_vel[0]:.2f}, '
        #         f'线速度y={self.current_vel[1]:.2f}, '
        #         f'角速度={self.current_vel[2]:.2f}, '
        #         f'原始角速度={msg.angular.z:.2f}, '
        #         f'rpy角度={self.current_rpy[2]:.2f}, '
        #         f'模式={angular_mode}')

    def send_command(self):
        """发送机器狗控制命令"""
        msg = self.create_motion_msg(
            vel_x=self.current_vel[0],
            vel_y=self.current_vel[1],
            vel_yaw=self.current_vel[2],
            rpy=self.current_rpy[2]
        )
        
        # 发布控制命令
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = DogNavigationControl()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()