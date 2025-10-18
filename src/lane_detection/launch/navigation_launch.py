# from launch import LaunchDescription
# from launch_ros.actions import Node
# from launch.actions import DeclareLaunchArgument, ExecuteProcess
# from launch.substitutions import LaunchConfiguration
# from ament_index_python.packages import get_package_share_directory
# import os

# def generate_launch_description():
#     # 获取包路径
#     pkg_share_dir = get_package_share_directory('lane_detection')
    
#     # 声明参数
#     use_sim_time = DeclareLaunchArgument(
#         'use_sim_time',
#         default_value='true',
#         description='Use simulation time if true')

#     # 静态TF发布节点 - map到vodom
#     map_to_vodom_static_tf = Node(
#         package='tf2_ros',
#         executable='static_transform_publisher',
#         name='map_to_vodom_broadcaster',
#         arguments=['0', '0', '0', '0', '0', '0', 'map', 'vodom'],
#         output='screen'
#     )
    
#     # 地图服务器节点
#     map_server = Node(
#         package='nav2_map_server',
#         executable='map_server',
#         name='map_server',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'yaml_filename': os.path.join(pkg_share_dir, 'maps', 'map.yaml'),
#             'use_orientation': True  
#         }]
#     )

#     # map_server 配置和激活命令
#     configure_map_server = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/map_server', 'configure'],
#         output='screen'
#     )

#     activate_map_server = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/map_server', 'activate'],
#         output='screen'
#     )

#     # 生命周期管理器
#     lifecycle_manager = Node(
#         package='nav2_lifecycle_manager',
#         executable='lifecycle_manager',
#         name='lifecycle_manager',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'autostart': True,
#             'node_names': [
#                 'amcl',
#                 'controller_server',
#                 'planner_server',
#                 'bt_navigator'
#             ]
#         }]
#     )
    
#     amcl = Node(
#         package='nav2_amcl',
#         executable='amcl',
#         name='amcl',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'base_frame_id': 'base_link',
#             'global_frame_id': 'map',
#             'odom_frame_id': 'vodom',
#             'scan_topic': '/D435_camera/points',
#             'min_particles': 500,
#             'max_particles': 3000,
#             'transform_tolerance': 0.2,
#             'update_min_d': 0.2,
#             'update_min_a': 0.2,
#             'resample_interval': 1,
#             'recovery_alpha_slow': 0.001,
#             'recovery_alpha_fast': 0.1,
#             'initial_pose': {
#                 'x': -0.85,  # 修改为地图原点x坐标
#                 'y': 16.4,   # 修改为地图原点y坐标
#                 'theta': 4.7123889,  # 修改为地图原点theta
#                 'covariance': [0.25, 0.0, 0.0, 0.0, 0.0, 0.0,
#                             0.0, 0.25, 0.0, 0.0, 0.0, 0.0,
#                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
#                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
#                             0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
#                             0.0, 0.0, 0.0, 0.0, 0.0, 0.06853891945200942]
#             }
#         }]
#     )

#     planner = Node(
#         package='nav2_planner',
#         executable='planner_server',
#         name='planner_server',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'planner_frequency': 1.0,
#             'max_planning_time': 5.0,
#             'expected_planner_frequency': 1.0,
#             'planner_plugin': 'nav2_navfn_planner/NavfnPlanner',
#             'planner_server.ros__parameters': {
#                 'planner_plugin': 'nav2_navfn_planner/NavfnPlanner',
#                 'planner_frequency': 1.0,
#                 'max_planning_time': 5.0,
#                 'expected_planner_frequency': 1.0,
#                 'use_sim_time': LaunchConfiguration('use_sim_time'),
#                 'publish_plan': True,  # 确保发布规划路径
#             }
#         }]
#     )

#     global_costmap = Node(
#         package='nav2_costmap_2d',
#         executable='nav2_costmap_2d',
#         name='global_costmap',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'global_frame': 'map',
#             'robot_base_frame': 'base_link',
#             'update_frequency': 1.0,
#             'publish_frequency': 1.0,
#             'transform_tolerance': 1.0,
#             'map_topic': '/map',
#             'subscribe_to_updates': True,  # 修改为True以接收地图更新
#             'rolling_window': False,
#             'width': 386,
#             'height': 66,
#             'resolution': 0.05,
#             'origin_x': -0.85,  # 修改为与AMCL一致
#             'origin_y': 16.4,   # 修改为与AMCL一致
#             'origin_theta': 4.7123889, 
#             'plugins': ['static_layer', 'obstacle_layer', 'inflation_layer'],
#             'static_layer': {
#                 'map_topic': '/map',
#                 'subscribe_to_updates': True,
#                 'track_unknown_space': True,
#                 'use_maximum': False,
#                 'unknown_cost_value': -1,
#                 'trinary_costmap': True,
#                 'enabled': True,
#                 'orientation': 4.7123889  # 添加方向参数
#             },
#             'obstacle_layer': {
#                 'enabled': True,
#                 'max_obstacle_height': 2.0,
#                 'min_obstacle_height': 0.0,
#                 'observation_sources': 'pointcloud',
#                 'pointcloud': {
#                     'topic': '/D435_camera/points',
#                     'sensor_frame': 'D435_camera_link',
#                     'data_type': 'PointCloud2',
#                     'clearing': True,
#                     'marking': True,
#                     'max_obstacle_height': 2.0,
#                     'min_obstacle_height': 0.0,
#                     'expected_update_rate': 1.0,
#                     'observation_persistence': 0.0,
#                     'inf_is_valid': False,
#                     'marking': True,
#                     'clearing': True,
#                     'min_z': 0.0,
#                     'max_z': 2.0,
#                     'voxel_min_points': 0,
#                     'voxel_size': 0.05,
#                     'raytrace_range': 5.0,
#                     'obstacle_range': 5.0,
#                     'transform_tolerance': 0.5
#                 }
#             },
#             'inflation_layer': {
#                 'enabled': True,
#                 'cost_scaling_factor': 3.0,
#                 'inflation_radius': 0.55
#             }
#         }]
#     )




#     # 修改控制器节点参数
#     controller = Node(
#         package='nav2_controller',
#         executable='controller_server',
#         name='controller_server',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'controller_frequency': 20.0,
#             'min_x_velocity_threshold': 0.0001,
#             'min_y_velocity_threshold': 0.0001,
#             'min_theta_velocity_threshold': 0.0001,
#             'controller_plugins': ['FollowPath'],
#             'progress_checker_plugins': ['progress_checker'],
#             'goal_checker_plugins': ['goal_checker'],
#             'progress_checker': {
#                 'plugin': 'nav2_controller::SimpleProgressChecker',
#                 'required_movement_radius': 0.5,
#                 'movement_time_allowance': 10.0
#             },
#             'goal_checker': {
#                 'plugin': 'nav2_controller::SimpleGoalChecker',
#                 'xy_goal_tolerance': 0.25,
#                 'yaw_goal_tolerance': 0.25,
#                 'stateful': True
#             },
#             'FollowPath': {
#                 'plugin': 'dwb_core::DWBLocalPlanner',
#                 'critics': [
#                     'RotateToGoal',
#                     'Oscillation',
#                     'BaseObstacle',
#                     'GoalAlign',
#                     'PathAlign',
#                     'PathDist',
#                     'GoalDist'
#                 ],
#                 'RotateToGoal': {
#                     'critic_plugin': 'dwb_critics::RotateToGoalCritic',
#                     'enabled': True
#                 },
#                 'Oscillation': {
#                     'critic_plugin': 'dwb_critics::OscillationCritic',
#                     'enabled': True
#                 },
#                 'BaseObstacle': {
#                     'critic_plugin': 'dwb_critics::BaseObstacleCritic',
#                     'enabled': True
#                 },
#                 'GoalAlign': {
#                     'critic_plugin': 'dwb_critics::GoalAlignCritic',
#                     'enabled': True
#                 },
#                 'PathAlign': {
#                     'critic_plugin': 'dwb_critics::PathAlignCritic',
#                     'enabled': True
#                 },
#                 'PathDist': {
#                     'critic_plugin': 'dwb_critics::PathDistCritic',
#                     'enabled': True
#                 },
#                 'GoalDist': {
#                     'critic_plugin': 'dwb_critics::GoalDistCritic',
#                     'enabled': True
#                 }
#             }
#         }]
#     )

#     # 修改导航节点参数
#     navigation = Node(
#         package='nav2_bt_navigator',
#         executable='bt_navigator',
#         name='bt_navigator',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time'),
#             'global_frame': 'map',
#             'robot_base_frame': 'base_link',
#             'odom_topic': '/vodom',
#             'bt_xml_filename': os.path.join(pkg_share_dir, 'config', 'navigate_w_replanning_and_recovery.xml'),
#             'default_bt_xml_filename': os.path.join(pkg_share_dir, 'config', 'navigate_w_replanning_and_recovery.xml'),
#             'behavior_tree': {
#                 'navigate_to_pose': {
#                     'bt_xml_filename': os.path.join(pkg_share_dir, 'config', 'navigate_w_replanning_and_recovery.xml')
#                 }
#             }
#         }]
#     )

#     # 机器狗控制节点
#     dog_control = Node(
#         package='lane_detection',
#         executable='dog_control',
#         name='dog_control',
#         output='screen',
#         parameters=[{
#             'use_sim_time': LaunchConfiguration('use_sim_time')
#         }]
#     )

#     configure_controller = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/controller_server', 'configure'],
#         output='screen'
#     )

#     activate_controller = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/controller_server', 'activate'],
#         output='screen'
#     )
    
#     configure_planner = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/planner_server', 'configure'],
#         output='screen'
#     )

#     activate_planner = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/planner_server', 'activate'],
#         output='screen'
#     )
#         # global_costmap的配置和激活命令
#     configure_global_costmap = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/global_costmap', 'configure'],
#         output='screen'
#     )

#     activate_global_costmap = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/global_costmap', 'activate'],
#         output='screen'
#     )

#     # AMCL 配置和激活命令
#     configure_amcl = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/amcl', 'configure'],
#         output='screen'
#     )

#     activate_amcl = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/amcl', 'activate'],
#         output='screen'
#     )

#     configure_navigator = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/bt_navigator', 'configure'],
#         output='screen'
#     )

#     activate_navigator = ExecuteProcess(
#         cmd=['ros2', 'lifecycle', 'set', '/bt_navigator', 'activate'],
#         output='screen'
#     )



#     # 修改启动描述，添加 planner 的配置和激活命令
#     ld = LaunchDescription()
#     ld.add_action(use_sim_time)
#     ld.add_action(map_to_vodom_static_tf)
#     ld.add_action(map_server)
#     ld.add_action(configure_map_server)
#     ld.add_action(activate_map_server)
#     ld.add_action(ExecuteProcess(
#         cmd=['sleep', '2'],
#         output='screen'
#     ))
#     ld.add_action(global_costmap)
#     ld.add_action(configure_global_costmap)  # 添加配置命令
#     ld.add_action(activate_global_costmap)   # 添加激活命令
#     ld.add_action(ExecuteProcess(
#         cmd=['sleep', '2'],
#         output='screen'
#     ))
#     ld.add_action(lifecycle_manager)
#     ld.add_action(amcl)
#     ld.add_action(configure_amcl)  # 添加 AMCL 配置命令
#     ld.add_action(activate_amcl)   # 添加 AMCL 激活命令
#     ld.add_action(controller)
#     ld.add_action(configure_controller)
#     ld.add_action(activate_controller)
#     ld.add_action(planner)
#     ld.add_action(configure_planner)
#     ld.add_action(activate_planner)
#     ld.add_action(navigation)
#     ld.add_action(configure_navigator)
#     ld.add_action(activate_navigator)
#     ld.add_action(dog_control)
    
#     return ld










from launch import LaunchDescription
from launch_ros.actions import Node, LifecycleNode
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 获取包路径
    pkg_share_dir = get_package_share_directory('lane_detection')
    
    # 声明参数
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time if true')

    # 静态TF发布节点 - map到vodom
    map_to_vodom_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_vodom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'vodom'],
        output='screen'
    )
    
    # 使用LifecycleNode来管理map_server
    map_server = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',  # 添加namespace参数
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'yaml_filename': os.path.join(pkg_share_dir, 'maps', 'map.yaml'),
            'use_orientation': True  
        }]
    )

    # 生命周期管理器
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager',
        namespace='',  # 添加namespace参数
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': True,
            'node_names': ['map_server']
        }]
    )

    # 简单的路径规划节点
    simple_planner = Node(
        package='lane_detection',
        executable='planner',
        name='planner',
        namespace='',  # 添加namespace参数
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }]
    )

    # 启动描述
    ld = LaunchDescription()
    ld.add_action(use_sim_time)
    ld.add_action(map_to_vodom_static_tf)
    ld.add_action(map_server)
    ld.add_action(lifecycle_manager)
    ld.add_action(ExecuteProcess(
        cmd=['sleep', '2'],  # 等待map_server完全启动
        output='screen'
    ))
    # ld.add_action(simple_planner)
    
    return ld