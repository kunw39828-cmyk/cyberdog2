#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from msgs_lane.srv import ArrowDetection
import time
import math

class GreenArrowDetectorClient(Node):
    def __init__(self):
        super().__init__('green_arrow_detector_client')
        
        # 创建服务客户端
        self.arrow_client = self.create_client(ArrowDetection, 'arrowdetection')

        self.waypoints = []
        
        # 等待服务可用
        while not self.arrow_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('等待箭头检测服务...')
        
        self.get_logger().info('箭头检测服务已就绪')
        
        # 发送一次检测请求
        self.detect_arrow()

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
        """处理服务响应"""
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
            
        except Exception as e:
            self.get_logger().error(f'服务调用失败: {str(e)}')
            # 发生错误时也关闭节点
            self.destroy_node()
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = GreenArrowDetectorClient()
    rclpy.spin(node)

if __name__ == '__main__':
    main()