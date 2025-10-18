import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from protocol.msg import MotionServoCmd
from tf2_ros import TransformListener, Buffer
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
import numpy as np
import math

class SimplePathPlanner(Node):
    def __init__(self):
        super().__init__('simple_path_planner')
        
        # 添加调试信息
        self.get_logger().info('Starting SimplePathPlanner node...')
        
        # 检查话题列表
        topics = self.get_topic_names_and_types()
        self.get_logger().info(f'Available topics: {topics}')
        
        # 创建匹配地图服务器的QoS配置
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )
        
        # 订阅地图
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            qos_profile)
        self.get_logger().info('Created map subscription with TRANSIENT_LOCAL durability')
            
        # 创建TF监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.get_logger().info('Created TF listener')
            
        # 发布机器狗控制命令
        self.dog_cmd_pub = self.create_publisher(
            MotionServoCmd,
            'motion_servo_cmd',
            10)
        self.get_logger().info('Created motion command publisher')
            
        # 发布路径（用于可视化）
        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            10)
        self.get_logger().info('Created path publisher')
            
        self.map_data = None
        self.current_pose = None
        self.goal_pose = None
        self.map_received = False
        
        # 创建定时器
        self.timer = self.create_timer(0.1, self.control_loop)
        
        # 添加调试信息
        self.get_logger().info('SimplePathPlanner node initialization completed')
        
    def map_callback(self, msg):
        """地图回调函数"""
        self.get_logger().info('Map callback triggered')
        self.map_data = msg
        self.map_received = True
        self.get_logger().info(f'Received map data: width={msg.info.width}, height={msg.info.height}, resolution={msg.info.resolution}')
        self.get_logger().info(f'Map origin: x={msg.info.origin.position.x}, y={msg.info.origin.position.y}')
        
    def get_current_pose(self):
        """从TF获取当前位置"""
        try:
            # 从base_link到map的变换
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time())
            
            # 创建PoseStamped消息
            pose = PoseStamped()
            pose.header = transform.header
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            
            self.get_logger().info(f'Current pose: x={pose.pose.position.x}, y={pose.pose.position.y}')
            return pose
            
        except Exception as e:
            self.get_logger().warn(f'Could not get transform: {str(e)}')
            return None
            
    def set_goal(self, x, y):
        """设置目标点"""
        if not self.map_received:
            self.get_logger().warn('Map data not received yet, cannot set goal')
            return
            
        # 检查目标点是否在可通行区域
        grid_x, grid_y = self.world_to_grid(x, y)
        if not self.is_valid_position((grid_x, grid_y)):
            self.get_logger().error(f'Goal point ({x}, {y}) is not in free space!')
            return
            
        self.goal_pose = (x, y)
        self.get_logger().info(f'Set goal: x={x}, y={y}')
        if self.map_data and self.current_pose:
            self.plan_path()
            
    def plan_path(self):
        """使用A*算法规划路径"""
        if not self.map_data or not self.current_pose or not self.goal_pose:
            self.get_logger().warn('Cannot plan path: missing data')
            return
            
        # 将世界坐标转换为栅格坐标
        start = self.world_to_grid(
            self.current_pose.pose.position.x,
            self.current_pose.pose.position.y)
        goal = self.world_to_grid(
            self.goal_pose[0],
            self.goal_pose[1])
            
        self.get_logger().info(f'Planning path from {start} to {goal}')
            
        # A*算法
        path = self.a_star(start, goal)
        
        if path:
            self.get_logger().info(f'Path found with {len(path)} points')
            # 将路径转换为世界坐标
            world_path = [self.grid_to_world(x, y) for x, y in path]
            self.publish_path(world_path)
        else:
            self.get_logger().warn('No path found')
            
    def a_star(self, start, goal):
        """A*算法实现"""
        open_set = {start}
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        
        while open_set:
            current = min(open_set, key=lambda x: f_score.get(x, float('inf')))
            if current == goal:
                return self.reconstruct_path(came_from, current)
                
            open_set.remove(current)
            
            for neighbor in self.get_neighbors(current):
                tentative_g_score = g_score[current] + 1
                if tentative_g_score < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal)
                    if neighbor not in open_set:
                        open_set.add(neighbor)
                        
        return None
        
    def publish_path(self, path):
        """发布路径用于可视化"""
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        for point in path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
            
        self.path_pub.publish(path_msg)
        
    def control_loop(self):
        """控制循环"""
        # 获取当前位置
        self.current_pose = self.get_current_pose()
        
        if not self.current_pose or not self.goal_pose:
            return
            
        # 检查当前位置是否在可通行区域
        current_grid = self.world_to_grid(
            self.current_pose.pose.position.x,
            self.current_pose.pose.position.y)
        if not self.is_valid_position(current_grid):
            self.get_logger().error('Robot is not in free space!')
            return
            
        # 计算到目标点的距离和角度
        dx = self.goal_pose[0] - self.current_pose.pose.position.x
        dy = self.goal_pose[1] - self.current_pose.pose.position.y
        distance = math.sqrt(dx*dx + dy*dy)
        
        # 计算目标角度
        target_yaw = math.atan2(dy, dx)
        current_yaw = self.quaternion_to_yaw(self.current_pose.pose.orientation)
        angle_diff = self.normalize_angle(target_yaw - current_yaw)
        
        self.get_logger().info(f'Distance: {distance}, Angle diff: {angle_diff}')
        
        # 发布机器狗控制命令
        msg = MotionServoCmd()
        msg.motion_id = 308  # 快速行走
        msg.value = 2        # 快速步态
        msg.cmd_type = 1
        msg.cmd_source = 3
        
        # 根据角度差和距离设置速度
        if abs(angle_diff) > 0.1:  # 角度阈值
            # 转向时也保持一定的前进速度
            msg.vel_des = [0.1, 0.0, 0.0]  # 添加小速度前进
            msg.rpy_des = [0.0, 0.0, angle_diff * 0.5]  # 减小转向速度
            self.get_logger().info('Turning with forward motion')
        else:
            # 直行
            speed = min(0.5, distance * 0.5)  # 根据距离调整速度
            msg.vel_des = [speed, 0.0, 0.0]
            msg.rpy_des = [0.0, 0.0, 0.0]
            self.get_logger().info(f'Moving forward with speed: {speed}')
            
        # 设置其他参数
        msg.pos_des = [0.0, 0.0, 0.0]
        msg.acc_des = [0.0, 0.0, 0.0]
        msg.ctrl_point = [0.0, 0.0, 0.0]
        msg.foot_pose = [0.0, 0.0, 0.0]
        msg.step_height = [0.2, 0.2]  # 抬腿高度
        
        self.dog_cmd_pub.publish(msg)
        self.get_logger().info('Published motion command')
        
    def world_to_grid(self, x, y):
        """世界坐标转栅格坐标"""
        resolution = self.map_data.info.resolution
        origin_x = self.map_data.info.origin.position.x
        origin_y = self.map_data.info.origin.position.y
        grid_x = int((x - origin_x) / resolution)
        grid_y = int((y - origin_y) / resolution)
        return (grid_x, grid_y)
        
    def grid_to_world(self, grid_x, grid_y):
        """栅格坐标转世界坐标"""
        resolution = self.map_data.info.resolution
        origin_x = self.map_data.info.origin.position.x
        origin_y = self.map_data.info.origin.position.y
        world_x = grid_x * resolution + origin_x
        world_y = grid_y * resolution + origin_y
        return (world_x, world_y)
        
    def get_neighbors(self, pos):
        """获取相邻的可行走点"""
        neighbors = []
        for dx, dy in [(0,1), (1,0), (0,-1), (-1,0)]:
            new_pos = (pos[0] + dx, pos[1] + dy)
            if self.is_valid_position(new_pos):
                neighbors.append(new_pos)
        return neighbors
        
    def is_valid_position(self, pos):
        """检查位置是否有效（是否在白色区域）"""
        if pos[0] < 0 or pos[1] < 0:
            return False
        if pos[0] >= self.map_data.info.width or pos[1] >= self.map_data.info.height:
            return False
        index = pos[1] * self.map_data.info.width + pos[0]
        # 检查是否是白色区域（值为0）或未知区域（值为-1）
        return self.map_data.data[index] == 0 or self.map_data.data[index] == -1
        
    def heuristic(self, a, b):
        """曼哈顿距离"""
        return abs(a[0] - b[0]) + abs(a[1] - b[1])
        
    def reconstruct_path(self, came_from, current):
        """重建路径"""
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path
        
    def quaternion_to_yaw(self, q):
        """四元数转欧拉角"""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)
        
    def normalize_angle(self, angle):
        """角度归一化"""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    planner = SimplePathPlanner()
    
    # 等待地图数据
    while not planner.map_received:
        rclpy.spin_once(planner)
        planner.get_logger().info('Waiting for map data...')
        # 检查地图话题是否存在
        topics = planner.get_topic_names_and_types()
        if '/map' not in [topic[0] for topic in topics]:
            planner.get_logger().error('Map topic not found! Please check if map server is running.')
            break
    
    if planner.map_received:
        # 设置目标点
        planner.set_goal(-0.0914, 0.012)  # x, y
        rclpy.spin(planner)
    else:
        planner.get_logger().error('Failed to receive map data. Exiting...')
    
    planner.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()