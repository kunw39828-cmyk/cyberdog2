import os
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 获取与拼接默认路径
    cyberdog_nav2_dir = get_package_share_directory('lane_detection')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    rviz_config_dir = os.path.join(nav2_bringup_dir, 'rviz', 'nav2_default_view.rviz')
    
    # 创建 Launch 配置
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    map_yaml_path = LaunchConfiguration('map', 
        default=os.path.join(cyberdog_nav2_dir, 'maps', 'map.yaml'))
    nav2_param_path = LaunchConfiguration('params_file', 
        default=os.path.join(cyberdog_nav2_dir, 'config', 'nav2_params.yaml'))

    return launch.LaunchDescription([
        # 声明新的 Launch 参数
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=use_sim_time,
            description='Use simulation (Gazebo) clock if true'
        ),
        DeclareLaunchArgument(
            'map',
            default_value=map_yaml_path,
            description='Full path to map file to load'
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=nav2_param_path,
            description='Full path to param file to load'
        ),
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     name='map_to_vodom_broadcaster',
        #     arguments=['0', '0', '0', '0', '0', '0', 'vodom', 'odom']
        # ),

        # 设置坐标系变换
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_vodom_broadcaster',
            arguments=['0', '0', '0', '1.57079632679', '0', '0', 'map', 'vodom']
        ),

        # 启动导航系统
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [nav2_bringup_dir, '/launch', '/bringup_launch.py']
            ),
            launch_arguments={
                'map': map_yaml_path,
                'use_sim_time': use_sim_time,
                'params_file': nav2_param_path,
                'autostart': 'true',
                'use_composition': 'false',
                'use_respawn': 'false'
            }.items()
        ),

        # 机器狗控制节点
        Node(
            package='lane_detection',
            executable='dog_control',
            name='dog_control',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time
            }]
        ),
        Node(
            package='lane_detection',
            executable='arrow_service',
            name='arrow_service',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time
            }]
        ),

        Node(
            package='lane_detection',
            executable='qr_scan',
            name='qr_scan',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time
            }]
        ),

        # 设置初始位置（延迟20秒启动）
        # TimerAction(
        #     period=20.0,
        #     actions=[
        #         Node(
        #             package='lane_detection',
        #             executable='set_initial_pose',
        #             name='set_initial_pose',
        #             output='screen',
        #             parameters=[{
        #                 'use_sim_time': use_sim_time
        #             }]
        #         )
        #     ]
        # ),

        # 发送导航目标（延迟25秒启动）
        # TimerAction(
        #     period=25.0,
        #     actions=[
        #         Node(
        #             package='lane_detection',
        #             executable='send_goal',
        #             name='send_goal',
        #             output='screen',
        #             parameters=[{
        #                 'use_sim_time': use_sim_time
        #             }]
        #         )
        #     ]
        # ),

        # 启动RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        )
    ])