#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import struct
import os
import yaml
import cv2
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
from std_msgs.msg import Header

class OctomapToGridmap(Node):
    def __init__(self):
        super().__init__('octomap_to_gridmap')
        
        # 创建发布者
        self.grid_pub = self.create_publisher(
            OccupancyGrid,
            '/grid_map',
            10)
            
        # 设置文件路径
        self.map_dir = os.path.expanduser('/home/cyberdog_ws/src/lane_detection/database')
        self.octomap_path = os.path.join(self.map_dir, 'map.ot')
        self.pgm_path = os.path.join(self.map_dir, 'map.pgm')
        self.yaml_path = os.path.join(self.map_dir, 'map.yaml')
        
        # 设置参数
        self.resolution = 0.05  # 栅格图分辨率（米/像素）
        self.height_threshold = 0.1  # 高度阈值，用于提取地面层
        
        # 使用与 DogControl 相同的黄线检测范围
        self.yellow_lower = np.array([20, 100, 100])  # HSV下限
        self.yellow_upper = np.array([80, 255, 255])  # HSV上限
        
        self.get_logger().info('OctomapToGridmap 节点已启动')
        
        # 创建定时器，定期更新栅格图
        self.create_timer(1.0, self.update_gridmap)

    def load_octomap(self):
        """加载 OctoMap 文件"""
        try:
            with open(self.octomap_path, 'rb') as f:
                # 读取分辨率
                resolution = struct.unpack('d', f.read(8))[0]
                
                # 读取数据长度
                data_length = struct.unpack('I', f.read(4))[0]
                
                # 读取 OctoMap 数据
                data = f.read()
                octomap_array = np.frombuffer(data, dtype=np.uint8)
                
                self.get_logger().info(f'加载 OctoMap 数据: 长度={len(octomap_array)}, 分辨率={resolution}')
                
                return octomap_array, resolution
                
        except Exception as e:
            self.get_logger().error(f'加载 OctoMap 文件时出错: {str(e)}')
            return None, None

    def process_octomap(self, octomap_array, resolution):
        """处理 OctoMap 数据，提取黄线并转换为栅格图"""
        try:
            # 计算合适的图像尺寸
            # 找到最接近的平方数
            total_size = len(octomap_array)
            side_length = int(np.sqrt(total_size))
            while side_length * side_length > total_size:
                side_length -= 1
            
            self.get_logger().info(f'数据大小: {total_size}, 计算得到的边长: {side_length}')
            
            # 将数据复制到栅格图中
            data_flat = octomap_array[:side_length*side_length]
            grid_map = data_flat.reshape(side_length, side_length).copy()  # 使用copy()创建可写副本
            
            # 保存原始数据图像
            original_path = os.path.join(self.map_dir, 'original_data.png')
            cv2.imwrite(original_path, grid_map)
            self.get_logger().info(f'保存原始数据到: {original_path}')
            
            # 转换为 HSV 颜色空间
            hsv_image = cv2.cvtColor(grid_map, cv2.COLOR_GRAY2BGR)
            hsv_image = cv2.cvtColor(hsv_image, cv2.COLOR_BGR2HSV)
            
            # 创建黄色掩码
            yellow_mask = cv2.inRange(hsv_image, self.yellow_lower, self.yellow_upper)
            
            # 应用形态学操作来减少噪声
            kernel = np.ones((5,5), np.uint8)
            yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_OPEN, kernel)
            yellow_mask = cv2.morphologyEx(yellow_mask, cv2.MORPH_CLOSE, kernel)
            
            # 创建新的栅格图
            final_grid = np.zeros_like(grid_map)
            
            # 更新栅格图
            final_grid[yellow_mask > 0] = 100  # 障碍物
            final_grid[yellow_mask == 0] = 0   # 自由空间
            
            # 保存调试图像
            debug_path = os.path.join(self.map_dir, 'yellow_mask.png')
            cv2.imwrite(debug_path, yellow_mask)
            self.get_logger().info(f'保存黄线掩码到: {debug_path}')
            
            return final_grid
            
        except Exception as e:
            self.get_logger().error(f'处理 OctoMap 数据时出错: {str(e)}')
            import traceback
            self.get_logger().error(traceback.format_exc())
            return None

    def save_map_files(self, grid_map, resolution):
        """保存地图文件（.pgm 和 .yaml）"""
        try:
            # 确保目录存在
            os.makedirs(self.map_dir, exist_ok=True)
            
            # 保存 .pgm 文件
            cv2.imwrite(self.pgm_path, grid_map)
            
            # 创建并保存 .yaml 文件
            yaml_data = {
                'image': os.path.basename(self.pgm_path),
                'resolution': resolution,
                'origin': [-grid_map.shape[1] * resolution / 2, 
                          -grid_map.shape[0] * resolution / 2, 
                          0.0],
                'occupied_thresh': 0.65,
                'free_thresh': 0.25,
                'negate': 0
            }
            
            with open(self.yaml_path, 'w') as f:
                yaml.dump(yaml_data, f)
                
            self.get_logger().info(f'成功保存地图文件到: {self.map_dir}')
            
        except Exception as e:
            self.get_logger().error(f'保存地图文件时出错: {str(e)}')

    def create_occupancy_grid(self, grid_map, resolution):
        """创建 OccupancyGrid 消息"""
        grid_msg = OccupancyGrid()
        
        # 设置头部信息
        grid_msg.header = Header()
        grid_msg.header.frame_id = "map"
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        
        # 设置元数据
        grid_msg.info.resolution = resolution
        grid_msg.info.width = grid_map.shape[1]
        grid_msg.info.height = grid_map.shape[0]
        
        # 设置原点位置（假设原点在地图中心）
        grid_msg.info.origin = Pose()
        grid_msg.info.origin.position.x = -grid_map.shape[1] * resolution / 2
        grid_msg.info.origin.position.y = -grid_map.shape[0] * resolution / 2
        grid_msg.info.origin.position.z = 0.0
        
        # 设置地图数据
        grid_msg.data = grid_map.flatten().tolist()
        
        return grid_msg

    def update_gridmap(self):
        """更新栅格图"""
        try:
            # 加载 OctoMap
            octomap_array, resolution = self.load_octomap()
            if octomap_array is None:
                return
                
            # 处理 OctoMap 数据
            grid_map = self.process_octomap(octomap_array, resolution)
            if grid_map is None:
                return
                
            # 保存地图文件
            self.save_map_files(grid_map, resolution)
                
            # 创建并发布 OccupancyGrid 消息
            grid_msg = self.create_occupancy_grid(grid_map, resolution)
            self.grid_pub.publish(grid_msg)
            
            self.get_logger().info('成功更新栅格图')
            
        except Exception as e:
            self.get_logger().error(f'更新栅格图时出错: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = OctomapToGridmap()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()