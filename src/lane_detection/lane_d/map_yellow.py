#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
import numpy as np
import struct
import tf2_ros
from std_msgs.msg import Header
from geometry_msgs.msg import TransformStamped
import math
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy

class YellowLineOctoMapDetector(Node):
    def __init__(self):
        super().__init__('yellow_line_octomap_detector')
        
        # 声明参数
        self.declare_parameters(
            namespace='',
            parameters=[
                ('h_min', 25),
                ('h_max', 35),
                ('s_min', 150),
                ('s_max', 255),
                ('v_min', 100),
                ('v_max', 255),
                ('min_height', -0.1),
                ('max_height', 0.1),
                ('obstacle_height', 0.3),
            ]
        )
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT  # Set reliability to best_effort
        )

        
        # 创建发布者 - 发布到octomap_server使用的话题
        self.obstacles_pub = self.create_publisher(
            PointCloud2,
            '/yellow_obstacles_cloud',  # octomap_server将订阅这个话题
            qos_profile)
            
        # 订阅原始点云
        self.subscription = self.create_subscription(
            PointCloud2,
            '/D435_camera/points',
            self.point_cloud_callback,
            qos_profile)
            
        # 设置TF监听器
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.get_logger().info('Yellow Line OctoMap Detector Started')

    def rgb_to_hsv(self, r, g, b):
        """将RGB颜色转换为HSV颜色空间"""
        r, g, b = r/255.0, g/255.0, b/255.0
        cmax = max(r, g, b)
        cmin = min(r, g, b)
        diff = cmax - cmin

        if diff == 0:
            h = 0
        elif cmax == r:
            h = 60 * ((g-b)/diff % 6)
        elif cmax == g:
            h = 60 * ((b-r)/diff + 2)
        else:
            h = 60 * ((r-g)/diff + 4)

        if h < 0:
            h += 360

        s = 0 if cmax == 0 else (diff/cmax) * 255
        v = cmax * 255

        return h, s, v

    def is_yellow_point(self, r, g, b):
        """判断一个点是否为黄色"""
        h, s, v = self.rgb_to_hsv(r, g, b)
        
        h_min = self.get_parameter('h_min').value
        h_max = self.get_parameter('h_max').value
        s_min = self.get_parameter('s_min').value
        s_max = self.get_parameter('s_max').value
        v_min = self.get_parameter('v_min').value
        v_max = self.get_parameter('v_max').value
        
        return (h_min <= h <= h_max and 
                s_min <= s <= s_max and 
                v_min <= v <= v_max)

    def transform_point(self, point, transform):
        """将点从一个坐标系转换到另一个坐标系"""
        translation = transform.transform.translation
        rotation = transform.transform.rotation

        x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
        
        rot_matrix = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
            [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
            [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)]
        ])

        point_np = np.array(point)
        transformed_point = np.dot(rot_matrix, point_np) + np.array([
            translation.x,
            translation.y,
            translation.z
        ])

        return transformed_point.tolist()

    def create_cloud(self, header, points):
        """创建PointCloud2消息"""
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        cloud_msg = PointCloud2()
        cloud_msg.header = header
        cloud_msg.height = 1
        cloud_msg.width = len(points)
        cloud_msg.fields = fields
        cloud_msg.is_bigendian = False
        cloud_msg.point_step = 12
        cloud_msg.row_step = cloud_msg.point_step * len(points)
        cloud_msg.is_dense = True

        cloud_msg.data = b''
        for point in points:
            cloud_msg.data += struct.pack('fff', point[0], point[1], point[2])

        return cloud_msg

    def point_cloud_callback(self, msg):
        """处理接收到的点云数据"""
        try:
            # 获取从相机到vodom的变换
            transform = self.tf_buffer.lookup_transform(
                'vodom',
                msg.header.frame_id,
                rclpy.time.Time(),
                rclpy.duration.Duration(seconds=0.1))
                
        except tf2_ros.TransformException as e:
            self.get_logger().warning(f'无法获取TF变换: {str(e)}')
            return

        min_height = self.get_parameter('min_height').value
        max_height = self.get_parameter('max_height').value
        obstacle_height = self.get_parameter('obstacle_height').value

        yellow_points = []
        
        offset_dict = {}
        for field in msg.fields:
            offset_dict[field.name] = field.offset

        point_step = msg.point_step
        for i in range(0, len(msg.data), point_step):
            try:
                x = struct.unpack('f', msg.data[i+offset_dict['x']:i+offset_dict['x']+4])[0]
                y = struct.unpack('f', msg.data[i+offset_dict['y']:i+offset_dict['y']+4])[0]
                z = struct.unpack('f', msg.data[i+offset_dict['z']:i+offset_dict['z']+4])[0]
                
                if not min_height <= z <= max_height:
                    continue

                rgb = struct.unpack('I', msg.data[i+offset_dict['rgb']:i+offset_dict['rgb']+4])[0]
                r = (rgb >> 16) & 0xff
                g = (rgb >> 8) & 0xff
                b = rgb & 0xff
                
                if self.is_yellow_point(r, g, b):
                    # 转换到vodom坐标系
                    p = self.transform_point([x, y, z], transform)
                    p[2] = obstacle_height  # 设置固定高度
                    yellow_points.append(p)
            except Exception as e:
                continue

        if yellow_points:
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'vodom'  # 使用vodom坐标系

            cloud_msg = self.create_cloud(header, yellow_points)
            self.obstacles_pub.publish(cloud_msg)
            
            self.get_logger().info(f'发布了 {len(yellow_points)} 个黄线障碍物点到OctoMap')

def main(args=None):
    rclpy.init(args=args)
    node = YellowLineOctoMapDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()