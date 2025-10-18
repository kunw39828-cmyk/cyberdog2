#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformListener, Buffer, TransformBroadcaster, StaticTransformBroadcaster
from sensor_msgs.msg import Image
from rclpy.time import Time
from rclpy.duration import Duration
from geometry_msgs.msg import TransformStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

class TfToOdom(Node):
    def __init__(self):
        super().__init__('tf_to_odom')
        

        self.tf_buffer = Buffer(Duration(seconds=5.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 添加静态 TF 广播器
        self.static_broadcaster = StaticTransformBroadcaster(self)
        
        reliable_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        self.tf_broadcaster = TransformBroadcaster(self, qos=reliable_qos)
        
        self.odom_pub = self.create_publisher(
            Odometry,
            'odom',
            reliable_qos
        )
        
        self.image_sub = self.create_subscription(
            Image,
            '/D435_camera/image_raw',
            self.image_callback,
            sensor_qos
        )
        
        self.last_transform = None
        self.last_transform_time = None
        
        # 发布静态转换
        self.publish_static_transform()
    
    def publish_static_transform(self):
        # 创建 odom -> vodom 的静态转换
        static_transform = TransformStamped()
        static_transform.header.stamp = self.get_clock().now().to_msg()
        static_transform.header.frame_id = 'odom'
        static_transform.child_frame_id = 'vodom'
        
        # 设置为单位变换（无偏移和旋转）
        static_transform.transform.translation.x = 0.0
        static_transform.transform.translation.y = 0.0
        static_transform.transform.translation.z = 0.0
        static_transform.transform.rotation.x = 0.0
        static_transform.transform.rotation.y = 0.0
        static_transform.transform.rotation.z = 0.0
        static_transform.transform.rotation.w = 1.0
        
        # 发布静态转换
        self.static_broadcaster.sendTransform(static_transform)
    
    def image_callback(self, msg):
        try:
            lookup_time = Time.from_msg(msg.header.stamp)
            timeout = Duration(seconds=0.5)
            
            try:
                trans = self.tf_buffer.lookup_transform(
                    'vodom',
                    'base_link',
                    lookup_time,
                    timeout=timeout
                )
                self.last_transform = trans
                self.last_transform_time = lookup_time
                
                # 创建并发布里程计消息
                odom = Odometry()
                odom.header.stamp = msg.header.stamp
                odom.header.frame_id = 'odom'
                odom.child_frame_id = 'base_link'
                
                odom.pose.pose.position.x = trans.transform.translation.x
                odom.pose.pose.position.y = trans.transform.translation.y
                odom.pose.pose.position.z = trans.transform.translation.z
                odom.pose.pose.orientation = trans.transform.rotation
                
                self.odom_pub.publish(odom)
                
                # 发布动态 TF 转换
                transform = TransformStamped()
                transform.header.stamp = msg.header.stamp
                transform.header.frame_id = 'odom'
                transform.child_frame_id = 'base_link'
                transform.transform = trans.transform
                
                self.tf_broadcaster.sendTransform(transform)
                
            except Exception as e:
                if self.last_transform is None:
                    self.get_logger().warning(f'无法获取转换且没有历史数据: {str(e)}')
                    return
                trans = self.last_transform
                self.get_logger().info('使用上一次的转换数据')
                
        except Exception as e:
            self.get_logger().error(f'处理图像回调时出错: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = TfToOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()