#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from nav_msgs.msg import OccupancyGrid
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters

class MapProcessor(Node):
    def __init__(self):
        super().__init__('map_processor')
        
        # QoS配置
        self.qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 参数声明
        self.declare_parameters(
            namespace='',
            parameters=[
                ('hsv_lower', [20, 100, 100]),
                ('hsv_upper', [80, 255, 255]),
                ('min_area', 500),
                ('debug_view', True),
                ('save_masks', False),
                ('obstacle_value', 100)
            ]
        )
        
        # 创建订阅器
        self.image_sub = message_filters.Subscriber(
            self,
            Image,
            '/D435_camera/image_raw',  # 修正的图像话题
            qos_profile=self.qos_profile
        )
        
        self.depth_sub = message_filters.Subscriber(
            self,
            Image,
            '/D435_camera/depth/image_raw',  # 修正的深度图像话题
            qos_profile=self.qos_profile
        )
        
        # 时间同步器
        self.ts = message_filters.TimeSynchronizer(
            [self.image_sub, self.depth_sub],
            10
        )
        self.ts.registerCallback(self.image_depth_callback)
        
        # 发布器
        self.mask_pub = self.create_publisher(
            Image,
            '/yellow_line/mask',
            10
        )
        
        self.modified_depth_pub = self.create_publisher(
            Image,
            '/modified_depth',
            10
        )
        
        # 创建CV Bridge
        self.bridge = CvBridge()
        
        self.get_logger().info('Map processor initialized')
    
    def detect_yellow_lines(self, image):
        """黄线检测方法"""
        try:
            # 获取参数
            hsv_lower = self.get_parameter('hsv_lower').value
            hsv_upper = self.get_parameter('hsv_upper').value
            min_area = self.get_parameter('min_area').value
            
            # 转换到HSV空间
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            
            # 创建颜色掩码
            color_mask = cv2.inRange(hsv, np.array(hsv_lower), np.array(hsv_upper))
            
            # 形态学处理
            kernel = np.ones((5,5), np.uint8)
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_OPEN, kernel)
            color_mask = cv2.morphologyEx(color_mask, cv2.MORPH_CLOSE, kernel)
            
            # 找到轮廓
            contours, _ = cv2.findContours(color_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            # 处理轮廓
            valid_mask = np.zeros_like(color_mask)
            for contour in contours:
                area = cv2.contourArea(contour)
                if area > min_area:
                    cv2.drawContours(valid_mask, [contour], -1, 255, -1)
            
            # 保存掩码数据（如果启用）
            if self.get_parameter('save_masks').value:
                timestamp = self.get_clock().now().to_msg().sec
                filename = f'yellow_mask_{timestamp}.csv'
                np.savetxt(filename, valid_mask, delimiter=',', fmt='%d')
                self.get_logger().info(f'Saved mask to: {filename}')
            
            # 显示调试视图
            if self.get_parameter('debug_view').value:
                cv2.imshow('Yellow Line Detection', valid_mask)
                cv2.waitKey(1)
            
            return valid_mask
            
        except Exception as e:
            self.get_logger().error(f'Yellow line detection error: {str(e)}')
            return None
    
    def modify_depth_image(self, depth_image, mask):
        """修改深度图像，将黄线区域标记为障碍物"""
        try:
            # 获取障碍物值参数
            obstacle_value = self.get_parameter('obstacle_value').value
            
            # 创建修改后的深度图像
            modified_depth = depth_image.copy()
            
            # 将黄线区域设置为障碍物深度值
            modified_depth[mask > 0] = obstacle_value
            
            return modified_depth
            
        except Exception as e:
            self.get_logger().error(f'Depth modification error: {str(e)}')
            return depth_image
    
    def image_depth_callback(self, rgb_msg, depth_msg):
        """处理RGB和深度图像的回调"""
        try:
            # 转换图像
            cv_image = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
            
            # 检测黄线
            mask = self.detect_yellow_lines(cv_image)
            if mask is None:
                return
            
            # 修改深度图像
            modified_depth = self.modify_depth_image(depth_image, mask)
            
            # 发布掩码图像
            mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding="mono8")
            mask_msg.header = rgb_msg.header
            self.mask_pub.publish(mask_msg)
            
            # 发布修改后的深度图像
            depth_msg = self.bridge.cv2_to_imgmsg(modified_depth, encoding="passthrough")
            depth_msg.header = depth_msg.header
            self.modified_depth_pub.publish(depth_msg)
            
        except Exception as e:
            self.get_logger().error(f'Callback error: {str(e)}')

def main(args=None):    
    rclpy.init(args=args)
    node = MapProcessor()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Node interrupted')
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()