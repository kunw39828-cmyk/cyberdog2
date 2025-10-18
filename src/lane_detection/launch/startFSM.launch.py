#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 启动motion_manager节点
    motion_manager_node = Node(
        package='motion_manager',
        executable='motion_manager',
        name='motion_manager',
        output='screen'
    )

    # 等待2秒后激活状态机
    activate_state_machine = ExecuteProcess(
        cmd=['ros2', 'service', 'call', 
             '/motion_managermachine_service',
             'protocol/srv/FsMachine',
             '{target_state: "Active"}'],
        output='screen'
    )

    # 创建延时动作
    delayed_activation = TimerAction(
        period=2.0,  # 延时2秒
        actions=[activate_state_machine]
    )

    return LaunchDescription([
        motion_manager_node,
        delayed_activation
    ])