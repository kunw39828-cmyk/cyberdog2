#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from octomap_msgs.msg import Octomap
import numpy as np
import os
import struct

class OctomapSaver(Node):
    def __init__(self):
        super().__init__('octomap_saver')
        
        # 创建订阅者
        self.subscription = self.create_subscription(
            Octomap,
            '/octomap_full',
            self.octomap_callback,
            10)
            
        # 创建保存路径
        self.save_path = os.path.expanduser('/home/cyberdog_ws/src/lane_detection/database/map.ot')
        
        # 确保目录存在
        os.makedirs(os.path.dirname(self.save_path), exist_ok=True)
        
        self.get_logger().info('OctomapSaver 节点已启动')
        self.get_logger().info(f'地图将保存到: {self.save_path}')

    def octomap_callback(self, msg):
        try:
            # 打印消息内容以便调试
            self.get_logger().info(f'收到 OctoMap 消息:')
            self.get_logger().info(f'分辨率: {msg.resolution}')
            self.get_logger().info(f'数据长度: {len(msg.data)}')
            self.get_logger().info(f'二进制标志: {msg.binary}')
            
            # 获取 OctoMap 数据
            octomap_data = msg.data
            
            # 获取分辨率
            resolution = msg.resolution
            
            # 将二进制数据转换为 numpy 数组
            octomap_array = np.frombuffer(octomap_data, dtype=np.uint8)
            
            # 保存为二进制文件
            self.save_octomap_binary(octomap_array, resolution)
            
            self.get_logger().info(f'成功保存地图到: {self.save_path}')
            
        except Exception as e:
            self.get_logger().error(f'保存地图时出错: {str(e)}')
            # 打印更详细的错误信息
            import traceback
            self.get_logger().error(traceback.format_exc())

    def save_octomap_binary(self, octomap_array, resolution):
        """保存 OctoMap 为二进制文件"""
        try:
            with open(self.save_path, 'wb') as f:
                # 写入文件头
                # 写入分辨率
                f.write(struct.pack('d', resolution))
                
                # 写入数据长度
                f.write(struct.pack('I', len(octomap_array)))
                
                # 写入 OctoMap 数据
                f.write(octomap_array.tobytes())
                
        except Exception as e:
            self.get_logger().error(f'写入文件时出错: {str(e)}')
            raise

def main(args=None):
    rclpy.init(args=args)
    node = OctomapSaver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()