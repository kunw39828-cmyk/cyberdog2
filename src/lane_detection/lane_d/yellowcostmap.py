import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
import numpy as np
import struct
import colorsys

class PointCloudViewer(Node):
    def __init__(self):
        super().__init__('pointcloud_viewer')
        self.subscription = self.create_subscription(
            PointCloud2,
            '/D435_camera/points',
            self.pointcloud_callback,
            10)
        
        # HSV颜色范围
        self.hsv_lower = [0, 0, 0]  # 黄色范围下限
        self.hsv_upper = [180, 255, 255]  # 黄色范围上限
        
    def rgb_to_hsv(self, r, g, b):
        # 将RGB值归一化到0-1范围
        r, g, b = r/255.0, g/255.0, b/255.0
        # 转换为HSV
        h, s, v = colorsys.rgb_to_hsv(r, g, b)
        # 将H值转换为0-180范围（OpenCV HSV范围）
        h = h * 180
        # 将S和V转换为0-255范围
        s = s * 255
        v = v * 255
        return [h, s, v]
        
    def is_in_hsv_range(self, hsv):
        h, s, v = hsv
        return (self.hsv_lower[0] <= h <= self.hsv_upper[0] and
                self.hsv_lower[1] <= s <= self.hsv_upper[1] and
                self.hsv_lower[2] <= v <= self.hsv_upper[2])
        
    def pointcloud_callback(self, msg):
        # 获取点云数据的字段信息
        fields = msg.fields
        point_step = msg.point_step
        row_step = msg.row_step
        total_points = msg.width * msg.height
        
        # 打印消息头信息
        print(f"\nPointCloud2 Message:")
        print(f"Height: {msg.height}")
        print(f"Width: {msg.width}")
        print(f"Total Points: {total_points}")
        print(f"Point Step: {point_step}")
        print(f"Row Step: {row_step}")
        print(f"Fields: {[field.name for field in fields]}")
        
        # 解析所有点
        data = msg.data
        yellow_points = []
        
        for i in range(total_points):
            point_data = data[i * point_step:(i + 1) * point_step]
            
            # 解析坐标
            x = struct.unpack('f', point_data[0:4])[0]
            y = struct.unpack('f', point_data[4:8])[0]
            z = struct.unpack('f', point_data[8:12])[0]
            
            # 解析RGB颜色
            rgb = struct.unpack('I', point_data[12:16])[0]
            r = (rgb >> 16) & 0xFF
            g = (rgb >> 8) & 0xFF
            b = rgb & 0xFF
            
            # 转换为HSV
            hsv = self.rgb_to_hsv(r, g, b)
            
            # 检查是否在HSV范围内
            if self.is_in_hsv_range(hsv):
                yellow_points.append((i, x, y, z, r, g, b, hsv))
        
        # 打印黄色点的信息
        print(f"\nFound {len(yellow_points)} yellow points:")
        for point in yellow_points:
            i, x, y, z, r, g, b, hsv = point
            print(f"Point {i}:")
            print(f"  Position: x={x:.3f}, y={y:.3f}, z={z:.3f}")
            print(f"  RGB: ({r}, {g}, {b})")
            print(f"  HSV: ({hsv[0]:.1f}, {hsv[1]:.1f}, {hsv[2]:.1f})")
            print("  ---")

def main(args=None):
    rclpy.init(args=args)
    node = PointCloudViewer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()