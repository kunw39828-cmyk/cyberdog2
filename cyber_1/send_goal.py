#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from msgs_lane.srv import ArrowDetection
import time
import math
from enum import Enum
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
            {'x': -0.57, 'y': 1.86, 'yaw': 1.5727 + 0.3*math.pi},
            {'x': -0.97, 'y': 2.05, 'yaw': 1.5727 + 0.41*math.pi},
            {'x': -1.69, 'y': 1.37, 'yaw': 1.5727 + 0.96*math.pi},  # 第一个目标点
            {'x': -1.45, 'y': 0.78, 'yaw': 1.5727 + 1.1*math.pi},  # 第一个目标点
            {'x': -1.26, 'y': 0.07, 'yaw': 1.5727 + 0.86*math.pi},#error
            {'x': -2.1, 'y': -0.47, 'yaw': 1.5727 + 0.41*math.pi},    # 第二个目标点
            {'x': -2.34, 'y': 1.01, 'yaw': 1.52},    # 第三个目标点
            {'x': -3.05, 'y': 1.95, 'yaw': 1.5727 + 0.41*math.pi},    # 第4个目标点
            {'x': -4.89, 'y': 0.51, 'yaw': 1.5727 + 0.4*math.pi},    # 第5个目标点
        ]
        
        # 创建导航动作客户端
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')


        # 创建箭头检测服务客户端
        self.arrow_client = self.create_client(ArrowDetection, 'arrowdetection')
        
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
            self.current_state = NavigationState.IDLE
            self.detect_arrow()  # 导航完成后直接执行箭头检测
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
    


    def detect_arrow(self):
        """执行箭头检测"""
        # 等待箭头检测服务可用
        while not self.arrow_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待箭头检测服务...')
        
        self.get_logger().info('箭头检测服务已就绪')
        
        # 创建请求
        request = ArrowDetection.Request()
        
        # 发送请求
        future = self.arrow_client.call_async(request)
        future.add_done_callback(self.detect_arrow_callback)
    
    def detect_arrow_callback(self, future):
        """处理箭头检测结果"""
        try:
            response = future.result()
            self.get_logger().info(f'检测到箭头: 方向={response.direction}, 角度={response.angle}')
            
            # 根据检测到的方向执行相应操作
            if response.direction == "左转":
                self.get_logger().info('执行左转动作')
                # 添加左转后的导航坐标
                left_turn_waypoint = {
                    'x': -5.38,  # 左转后的x坐标
                    'y': -0.35,   # 左转后的y坐标
                    'yaw': 1.5727 -0.585*math.pi  # 左转后的朝向
                }
                # 清空原有航点列表，添加新的航点
                self.waypoints = [left_turn_waypoint]
                # 重置航点索引
                self.current_waypoint_index = 0
                # 继续导航
                self.navigate_to_next_waypoint()
                
            elif response.direction == "右转":
                self.get_logger().info('执行右转动作')
                # 添加右转后的导航坐标
                right_turn_waypoint = {
                    'x': -5.42,   # 右转后的x坐标
                    'y': 1.98,  # 右转后的y坐标
                    'yaw': 1.5727 -0.585*math.pi  # 右转后的朝向
                }
                # 清空原有航点列表，添加新的航点
                self.waypoints = [right_turn_waypoint]
                # 重置航点索引
                self.current_waypoint_index = 0
                # 继续导航
                self.navigate_to_next_waypoint()
                
            elif response.direction == "直行":
                self.get_logger().info('检测到直行或未检测到箭头')
                # 可以添加直行后的导航坐标
                straight_waypoint = {
                    'x': -5.42,   # 右转后的x坐标
                    'y': 1.98,  # 右转后的y坐标
                    'yaw': 1.5727 - 0.58*math.pi  # 右转后的朝向
                }
                # 清空原有航点列表，添加新的航点
                self.waypoints = [straight_waypoint]
                # 重置航点索引
                self.current_waypoint_index = 0
                # 继续导航
                self.navigate_to_next_waypoint()
            
        except Exception as e:
            self.get_logger().error(f'箭头检测服务调用失败: {str(e)}')
        
        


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

if __name__ == '__main__':
    main()