#!/usr/bin/env python3 

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    rviz_config = os.path.join(
    get_package_share_directory("youbot_description"),
    "rviz","display.rviz")
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', 
        default_value='true', 
        description='Use simulation (Gazebo) clock if true'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')
    gazebo = IncludeLaunchDescription(
    PythonLaunchDescriptionSource(
        os.path.join(
            get_package_share_directory("youbot_description"),
            "launch",
            "gazebo.launch.py"
        )
    ),
    launch_arguments={
        "use_sim_time": use_sim_time
    }.items()
)
    
    controller = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("youbot_controller"),
            "launch",
            "controller.launch.py"
        ),
        launch_arguments={
            "use_sim_time": use_sim_time
        }.items()
    )

    scan_merger = Node(
    package='youbot_utils',
    executable='scan_merger_node',
    name='scan_merger',
    output='screen',
    parameters=[{
        'target_frame': 'base_link',
        'front_topic': '/scan_front',
        'rear_topic': '/scan_rear',
        'output_topic': '/scan',
        'angle_increment': 0.0058,   # match your actual lidar resolution
        'range_min': 0.05,
        'range_max': 12.0,
    }],
)
    
    navigation = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("youbot_navigation"),
            "launch",
            "navigation.launch.py"
        ),
        launch_arguments={
            "use_sim_time": use_sim_time
        }.items()
    )
    rviz_node = Node(
    package="rviz2",
    executable="rviz2",
    name="rviz2",
    output="screen",
    arguments=["-d", rviz_config],
    parameters=[{"use_sim_time": use_sim_time}]
    )   
    return LaunchDescription([
        declare_use_sim_time_cmd,
        gazebo,
        controller,
        scan_merger,
        navigation,
        rviz_node,
    ])
