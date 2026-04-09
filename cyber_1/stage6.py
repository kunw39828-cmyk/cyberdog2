#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from protocol.msg import MotionServoCmd
import time
import math
from enum import Enum
import os
import signal
import subprocess

class NavigationState(Enum):
    IDLE = 0
    NAVIGATING = 1
    PAUSED = 2
    ERROR = 3

class MultiGoalNavigator(Node):
    def __init__(self):
        super().__init__('multi_goal_navigator')
        
        # 定义多个目标点
        self.waypoints = [
            # {'x': -0.93, 'y': 1.97, 'yaw': 1.5727 + 0.41*math.pi},    # 第4个目标点


            {'x': -14.96, 'y': 1.72, 'yaw': 1.5-1.1*math.pi},    # 第三个目标点
            {'x': -14.96, 'y': -0.24, 'yaw': 1.5727 -1.1*math.pi},    # 第4个目标点
            {'x': -15.7, 'y': -0.25, 'yaw': 1.5727 -0.59*math.pi},  # 第一个目标点
            {'x': -12.4, 'y': -0.32, 'yaw': 1.5727 -0.59*math.pi},    # 第二个目标点
            # {'x': -4.89, 'y': 0.51, 'yaw': 1.5727 + 0.4*math.pi},    # 第5个目标点
        ]
        
        # 创建导航动作客户端
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # 导航状态
        self.current_state = NavigationState.IDLE
        self.current_waypoint_index = 0
        self.max_retries = 3
        self.retry_count = 0
        self.wait_time = 2.0  # 到达目标点后的等待时间
        
        # 等待导航服务器就绪
        self.get_logger().info('等待导航服务器...')
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('导航服务器未就绪！')
            self.current_state = NavigationState.ERROR
            return
        self.get_logger().info('导航服务器已就绪')
        
        # 开始导航
        self.navigate_to_next_waypoint()
    
    def navigate_to_next_waypoint(self):
        if self.current_state == NavigationState.ERROR:
            self.get_logger().error('导航处于错误状态，请检查错误原因！')
            return
            
        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info('所有目标点导航完成！')
            self.current_state = NavigationState.PAUSED
            # self.stop_motion()  # 导航完成后停止运动
            self.cleanup_and_shutdown()
            return
        
        waypoint = self.waypoints[self.current_waypoint_index]
        self.get_logger().info(f'导航到目标点 {self.current_waypoint_index + 1}: x={waypoint["x"]}, y={waypoint["y"]}')
        
        # 创建目标消息
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = waypoint['x']
        goal_msg.pose.pose.position.y = waypoint['y']
        goal_msg.pose.pose.position.z = 0.0
        
        # 设置方向（四元数）
        yaw = waypoint['yaw']
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2)
        
        # 发送目标并等待结果
        self.current_state = NavigationState.NAVIGATING
        self.send_goal_future = self.nav_client.send_goal_async(goal_msg)
        self.send_goal_future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('目标被拒绝！')
            self.handle_navigation_failure()
            return
        
        self.get_logger().info('目标被接受，开始导航...')
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)
    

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

            
            return msg




    # def stop_motion(self):
    #     """发送停止命令到motion_servo_cmd话题"""
    #     # 发送MotionServoCmd类型的停止命令
    #     msg = MotionServoCmd()
    #     msg.motion_id = 304  # 站立模式的motion_id
    #     msg.value = 2        # 垂直步态
    #     msg.cmd_type = 1     # 运动指令
    #     msg.cmd_source = 2   # 来源。切换到站立状态，再切换到跳跃
    #     self.motion_pub.publish(msg)
        
    #     # 发送Float64MultiArray类型的停止命令
    #     float_msg = Float64MultiArray()
    #     float_msg.data = [0.0, 0.0, 0.0]  # 设置所有运动参数为0
    #     self.motion_pub.publish(float_msg)
        
    #     self.get_logger().info('已发送停止命令到motion_servo_cmd话题')

    def cleanup_and_shutdown(self):
        
        try:
            ps_cmd = "ps aux | grep dog_control"
            result = subprocess.run(ps_cmd, shell=True, capture_output=True, text=True)
            
            # 解析输出并获取第一个进程ID
            pid_to_kill = None
            for line in result.stdout.split('\n'):
                if 'node:=dog_control' in line and 'grep' not in line and line.strip():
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
                
        except Exception as e:
            self.get_logger().error(f'发送停止命令时出错: {str(e)}')

    

        


    def get_result_callback(self, future):
        try:
            result = future.result().result
            if result:
                self.get_logger().info('到达当前目标点！')
                self.retry_count = 0  # 重置重试计数
                self.current_waypoint_index += 1
                self.current_state = NavigationState.PAUSED
                
                # 等待一段时间后前往下一个目标点
                time.sleep(self.wait_time)
                self.navigate_to_next_waypoint()
            else:
                self.get_logger().error('导航失败！')
                self.handle_navigation_failure()
        except Exception as e:
            self.get_logger().error(f'导航结果处理出错: {str(e)}')
            self.handle_navigation_failure()

   
            
    
    def handle_navigation_failure(self):
        self.retry_count += 1
        if self.retry_count < self.max_retries:
            self.get_logger().info(f'尝试重新导航 (第 {self.retry_count} 次重试)...')
            time.sleep(1.0)  # 等待一段时间后重试
            self.navigate_to_next_waypoint()
        else:
            self.get_logger().error('达到最大重试次数，导航终止！')
            self.current_state = NavigationState.ERROR
    
    def pause_navigation(self):
        if self.current_state == NavigationState.NAVIGATING:
            self.current_state = NavigationState.PAUSED
            self.get_logger().info('导航已暂停')
    
    def resume_navigation(self):
        if self.current_state == NavigationState.PAUSED:
            self.current_state = NavigationState.IDLE
            self.get_logger().info('导航已恢复')
            self.navigate_to_next_waypoint()

def main(args=None):
    rclpy.init(args=args)
    try:
        node = MultiGoalNavigator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('导航被用户中断')
    finally:
        node.destroy_node()
        rclpy.shutdown()
        node.cleanup_and_shutdown()

if __name__ == '__main__':
    main()