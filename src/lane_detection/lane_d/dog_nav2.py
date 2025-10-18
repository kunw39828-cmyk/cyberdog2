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
from typing import List, Dict, Optional

class NavigationState(Enum):
    IDLE = 0
    NAVIGATING = 1
    PAUSED = 2
    ERROR = 3
    COMPLETED = 4

class MultiGoalNavigator(Node):
    def __init__(self, node_name: str = 'multi_goal_navigator'):
        super().__init__(node_name)
        
        # 可配置参数
        self.declare_parameter('max_retries', 3)
        self.declare_parameter('wait_time', 2.0)
        self.declare_parameter('waypoints', [])
        
        # 初始化参数
        self.max_retries = self.get_parameter('max_retries').value
        self.wait_time = self.get_parameter('wait_time').value
        self.waypoints = self.get_parameter('waypoints').value
        
        # 创建导航动作客户端
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # 导航状态
        self.current_state = NavigationState.IDLE
        self.current_waypoint_index = 0
        self.retry_count = 0
        
        # 等待导航服务器就绪
        self.get_logger().info('等待导航服务器...')
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('导航服务器未就绪！')
            self.current_state = NavigationState.ERROR
            return
        self.get_logger().info('导航服务器已就绪')

    def set_waypoints(self, waypoints: List[Dict[str, float]]):
        """设置导航路径点"""
        self.waypoints = waypoints
        self.current_waypoint_index = 0
        self.retry_count = 0
        self.current_state = NavigationState.IDLE
        self.get_logger().info(f'已设置 {len(waypoints)} 个导航点')

    def set_max_retries(self, max_retries: int):
        """设置最大重试次数"""
        self.max_retries = max_retries
        self.get_logger().info(f'已设置最大重试次数为 {max_retries}')

    def set_wait_time(self, wait_time: float):
        """设置到达目标点后的等待时间"""
        self.wait_time = wait_time
        self.get_logger().info(f'已设置等待时间为 {wait_time} 秒')

    def start_navigation(self):
        """开始导航"""
        if not self.waypoints:
            self.get_logger().error('未设置导航路径点！')
            return False
        
        self.current_waypoint_index = 0
        self.retry_count = 0
        self.current_state = NavigationState.IDLE
        self.navigate_to_next_waypoint()
        return True

    def is_navigation_completed(self) -> bool:
        """检查导航是否完成"""
        return self.current_state == NavigationState.COMPLETED

    def navigate_to_next_waypoint(self):
        if self.current_state == NavigationState.ERROR:
            self.get_logger().error('导航处于错误状态，请检查错误原因！')
            return False
            
        if self.current_waypoint_index >= len(self.waypoints):
            self.get_logger().info('所有目标点导航完成！')
            self.current_state = NavigationState.COMPLETED
            
            return True
        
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
        return True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('目标被拒绝！')
            self.handle_navigation_failure()
            return
        
        self.get_logger().info('目标被接受，开始导航...')
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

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

    def stop_navigation(self):
        """end导航"""
        if self.current_state == NavigationState.COMPLETED:
            self.current_state = NavigationState.PAUSED
            self.get_logger().info('导航已end')
            return True
        return False

    def pause_navigation(self):
        """暂停导航"""
        if self.current_state == NavigationState.NAVIGATING:
            self.current_state = NavigationState.PAUSED
            self.get_logger().info('导航已暂停')
            return True
        return False

    def resume_navigation(self):
        """恢复导航"""
        if self.current_state == NavigationState.PAUSED:
            self.current_state = NavigationState.IDLE
            self.get_logger().info('导航已恢复')
            self.navigate_to_next_waypoint()
            return True
        return False

    def get_navigation_state(self) -> NavigationState:
        """获取当前导航状态"""
        return self.current_state

    def cleanup_and_shutdown(self):
        """清理并关闭节点"""
        try:
            ps_cmd = "ps aux | grep dog_control"
            result = subprocess.run(ps_cmd, shell=True, capture_output=True, text=True)
            
            pid_to_kill = None
            for line in result.stdout.split('\n'):
                if 'node:=dog_control' in line and 'grep' not in line and line.strip():
                    try:
                        pid = int(line.split()[1])
                        pid_to_kill = pid
                        self.get_logger().info(f'找到进程 PID: {pid}, 命令: {line}')
                        break
                    except (IndexError, ValueError) as e:
                        self.get_logger().warn(f'解析进程信息时出错: {str(e)}')
                        continue
            
            if pid_to_kill is not None:
                try:
                    self.get_logger().info(f'正在终止进程 PID: {pid_to_kill}')
                    os.kill(pid_to_kill, signal.SIGTERM)
                    time.sleep(0.5)
                    self.get_logger().info('已终止进程')
                except ProcessLookupError:
                    self.get_logger().warn(f'进程 {pid_to_kill} 不存在')
                except Exception as e:
                    self.get_logger().error(f'终止进程 {pid_to_kill} 时出错: {str(e)}')
            else:
                self.get_logger().info('未找到需要终止的进程')
                
        except Exception as e:
            self.get_logger().error(f'发送停止命令时出错: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    try:
        node = MultiGoalNavigator()
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('导航被用户中断')
    finally:
        node.destroy_node()

if __name__ == '__main__':
    main()