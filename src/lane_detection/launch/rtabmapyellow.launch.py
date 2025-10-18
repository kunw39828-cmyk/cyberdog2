from ament_index_python.packages import get_package_share_directory
import os
from launch import LaunchDescription
from launch.actions import TimerAction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share_dir = get_package_share_directory('lane_detection')
    database_path = os.path.join(pkg_share_dir, 'database', 'rtabmap.db')
    map_save_dir = os.path.join(pkg_share_dir, 'maps')
    
    # 创建必要的目录
    os.makedirs(os.path.dirname(database_path), exist_ok=True)
    os.makedirs(map_save_dir, exist_ok=True)

    # 删除旧的数据库文件
    if os.path.exists(database_path):
        os.remove(database_path)

    # 删除旧的OctoMap文件
    octomap_file = os.path.join(map_save_dir, 'map.ot')
    if os.path.exists(octomap_file):
        os.remove(octomap_file)


    # 点云转换节点
    point_cloud_node = Node(
        package='image_proc',
        executable='point_cloud_xyzrgb_node',
        name='point_cloud_xyzrgb',
        remappings=[
            ('rgb/image_rect_color', '/D435_camera/color/image_raw'),
            ('rgb/camera_info', '/D435_camera/color/camera_info'),
            ('depth_registered/image_rect', '/D435_camera/depth/image_raw'),
            ('points', '/D435_camera/points')
        ],
        parameters=[{
            'queue_size': 5,
            'approximate_sync': True
        }]
    )

    # OctoMap服务器节点
    octomap_server_node = Node(
        package='octomap_server',
        executable='octomap_server_node',
        name='octomap_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'frame_id': 'D435_camera_link',
            'resolution': 0.05,
            'sensor_model/max_range': 5.0,
            'filter_ground': False,
            'compress_map': True,
            'incremental_2D_projection': True,
            'height_map': True,
            'colored_map': False,
            'publish_free_space': True,
            'latch': True,
            'pointcloud_min_z': -1.0,
            'pointcloud_max_z': 1.0,
            'save_directory': map_save_dir,
            'save_filename': 'map.ot'
        }],
        remappings=[
            ('cloud_in', '/D435_camera/points'),
            ('octomap_full', '/octomap_full'),
            ('octomap_binary', '/octomap_binary'),
        ]
    )

    rtabmap_node = Node(
        package='rtabmap_ros',
        executable='rtabmap',
        name='rtabmap',
        output='screen',
        parameters=[{
            'frame_id': 'D435_camera_link',
            'odom_frame_id': 'vodom',
            'map_frame_id': 'map',
            'database_path': database_path,

            # 基本订阅设置
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_scan': False,
            'subscribe_imu': True,
            'subscribe_odom': True,

            # 字典和特征提取参数
            'Kp/DetectorStrategy': '6',  # 使用SIFT检测器
            'Kp/MaxFeatures': '1000',
            'SIFT/ContrastThreshold': '0.02',
            'SIFT/EdgeThreshold': '10',
            'Vis/MinInliers': '15',
            'Vis/InlierDistance': '0.1',
            'Vis/MaxDepth': '10.0',
            'Vis/MaxFeatures': '1000',

            # 内存管理
            'Mem/InitWMWithAllNodes': 'false',
            'Mem/STMSize': '30',
            'Mem/BadSignaturesIgnored': 'true',
            'Mem/NotLinkedNodesKept': 'false',
            'Mem/RehearsalSimilarity': '0.45',
            'Mem/RehearsalIdUpdatedToNewOne': 'true',

            # RGBD设置
            'RGBD/ProximityBySpace': 'true',
            'RGBD/AngularUpdate': '0.1',
            'RGBD/LinearUpdate': '0.1',
            'RGBD/OptimizeFromGraphEnd': 'false',
            'RGBD/CreateOccupancyGrid': 'true',

            # 地图设置
            'Grid/FromDepth': 'true',
            'Grid/3D': 'true',
            'Grid/CellSize': '0.05',
            'Grid/RangeMin': '0.0',
            'Grid/RangeMax': '4.0',

            # 回环检测设置
            'RGBD/LoopClosureReextractFeatures': 'true',
            'Reg/Strategy': '0',
            'Reg/Force3DoF': 'true',
            'Loop/VerifyLoopClosure': 'true',
            'Loop/BundleAdjustment': '0',

            # 其他设置
            'Rtabmap/DetectionRate': '2',
            'Rtabmap/CreateIntermediateNodes': 'true',
            'RGBD/OptimizeMaxError': '0.1',
            'Optimizer/Strategy': '0',
            'Optimizer/Iterations': '20',
            'Optimizer/Epsilon': '0.001',

            # QoS设置
            'qos_image': 2,
            'qos_imu': 2,
            'qos_odom': 2,

            # TF设置
            'publish_tf': True,
            'publish_map_odom': True,
            'tf_delay': 0.05,
            'wait_for_transform': 0.2
        }],
        remappings=[
            ('rgb/image', '/D435_camera/image_raw'),
            ('rgb/camera_info', '/D435_camera/camera_info'),
            ('depth/image', '/D435_camera/depth/image_raw'),
            ('depth/camera_info', '/D435_camera/depth/camera_info'),
            ('imu', '/imu'),
            ('grid_map', '/map'),
            ('cloud_in', '/D435_camera/points')
        ]
    )

    rtabmapviz_node = Node(
        package='rtabmap_ros',
        executable='rtabmapviz',
        name='rtabmapviz',
        output='screen',
        parameters=[{
            'frame_id': 'D435_camera_link',
            'odom_frame_id': 'vodom',
            'map_frame_id': 'map',
            'subscribe_depth': True,
            'subscribe_rgb': True,
            'subscribe_odom': True,
            'subscribe_imu': True,
            'qos_image': 2,
            'qos_imu': 2,
            'qos_odom': 2,
            'wait_for_transform': 0.2
        }],
        remappings=[
            ('rgb/image', '/D435_camera/image_raw'),
            ('rgb/camera_info', '/D435_camera/camera_info'),
            ('depth/image', '/D435_camera/depth/image_raw'),
            ('depth/camera_info', '/D435_camera/depth/camera_info'),
            ('imu', '/imu'),
            ('cloud_in', '/D435_camera/points')
        ]
    )

    # 地图保存进程
    save_map_process = ExecuteProcess(
        cmd=['bash', '-c', f'''
            sleep 2
            echo "Saving map to {map_save_dir}/map"
            ros2 service call /octomap_server/save_map octomap_msgs/srv/SaveMap "{{filename: '{map_save_dir}/map.ot'}}"
            ros2 run nav2_map_server map_saver_cli -f {map_save_dir}/map --ros-args -p save_map_timeout:=10.0
            if [ $? -eq 0 ]; then
                echo "Map saved successfully"
                cp "{database_path}" "{map_save_dir}/rtabmap.db" 2>/dev/null || true
            else
                echo "Failed to save map"
            fi
        '''],
        output='screen'
    )

    # 注册退出事件处理器
    exit_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=rtabmap_node,
            on_exit=[save_map_process]
        )
    )

    # 延迟启动可视化节点
    delay_rtabmapviz = TimerAction(
        period=5.0,
        actions=[rtabmapviz_node]
    )

    # 静态TF发布
    map_to_vodom_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_vodom_broadcaster',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'vodom']
    )

    return LaunchDescription([
        point_cloud_node,
        octomap_server_node,
        rtabmap_node,
        delay_rtabmapviz,
        map_to_vodom_static_tf,
        exit_event_handler
    ])