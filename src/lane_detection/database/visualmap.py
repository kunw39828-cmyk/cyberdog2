#!/usr/bin/env python3
import numpy as np
import struct
import cv2
import os
import matplotlib.pyplot as plt

def visualize_octomap(octomap_path):
    try:
        # 读取文件
        with open(octomap_path, 'rb') as f:
            # 读取分辨率
            resolution = struct.unpack('d', f.read(8))[0]
            print(f"分辨率: {resolution}")
            
            # 读取数据长度
            data_length = struct.unpack('I', f.read(4))[0]
            print(f"数据长度: {data_length}")
            
            # 读取 OctoMap 数据
            data = f.read()
            octomap_array = np.frombuffer(data, dtype=np.uint8)
            
            # 计算合适的图像尺寸
            total_size = len(octomap_array)
            side_length = int(np.sqrt(total_size))
            while side_length * side_length > total_size:
                side_length -= 1
            
            print(f"图像尺寸: {side_length}x{side_length}")
            
            # 重塑数据为 2D 图像
            image = octomap_array[:side_length*side_length].reshape(side_length, side_length)
            
            # 使用 matplotlib 显示图像
            plt.figure(figsize=(10, 10))
            plt.imshow(image, cmap='gray')
            plt.colorbar()
            plt.title('OctoMap Visualization')
            plt.show()
            
            # 保存图像
            output_dir = os.path.dirname(octomap_path)
            output_path = os.path.join(output_dir, 'octomap_visualization.png')
            plt.imsave(output_path, image, cmap='gray')
            print(f"图像已保存到: {output_path}")
            
            # 显示数据统计信息
            print("\n数据统计信息:")
            print(f"最小值: {np.min(image)}")
            print(f"最大值: {np.max(image)}")
            print(f"平均值: {np.mean(image)}")
            print(f"非零值数量: {np.count_nonzero(image)}")
            
    except Exception as e:
        print(f"错误: {str(e)}")
        import traceback
        print(traceback.format_exc())

if __name__ == '__main__':
    octomap_path = '/home/cyberdog_ws/src/lane_detection/database/map.ot'
    visualize_octomap(octomap_path)