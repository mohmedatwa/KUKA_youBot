#/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    youbot_controller_dir = get_package_share_directory("delivery_twist")

    use_sim_time_arg = DeclareLaunchArgument(
        name="use_sim_time",
        default_value="true",
        description="Use simulated time"
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
    )
    
    youbot_controller= Node(
        package="controller_manager",
        executable="spawner",
        arguments=["mecanum_controller", 
                   "--controller-manager", 
                   "/controller_manager",
         ]
         ,
    )

    arm_controller= Node(
        package="controller_manager",
        executable="spawner",
        arguments=["kuka_arm_controller", 
                   "--controller-manager", 
                   "/controller_manager",
         ]
         ,
    )
    gripper_controller= Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", 
                   "--controller-manager", 
                   "/controller_manager",
         ]
         ,)
    

    odom_tf= Node(
        package='topic_tools',
        executable='relay',
        name='tf_odometry_relay',
        output='screen',
        arguments=['/mecanum_controller/tf_odometry', 'tf'],
    )

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joystick",
        output="screen",
        parameters=[
            os.path.join(youbot_controller_dir, "config", "joy_config.yaml"),
            {"use_sim_time": use_sim_time}
        ],
    )

    joy_teleop = Node(
        package="joy_teleop",
        executable="joy_teleop",
        name="joy_teleop",
        output="screen",
        parameters=[
            os.path.join(youbot_controller_dir, "config", "joy_teleop.yaml"),
            {"use_sim_time": use_sim_time}
        ],
    )

    twist_mux_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("twist_mux"),
                "launch",
                "twist_mux_launch.py"
            )
        ),
        launch_arguments={
            "cmd_vel_out": "cmd_vel_unstamped",
            "config_topics": os.path.join(youbot_controller_dir, "config", "twist_mux_topics.yaml"),
            "config_locks": os.path.join(youbot_controller_dir, "config", "twist_mux_locks.yaml"),
            "config_joy": os.path.join(youbot_controller_dir, "config", "twist_mux_joy.yaml"),
            "use_sim_time": use_sim_time,
        }.items()
    )
    twist_stamper=Node(
        package="twist_stamper",
        executable="twist_stamper",
        name="twist_stamper",
        output="screen",
        remappings=[("cmd_vel_in","/cmd_vel_unstamped"),
                    ("cmd_vel_out","/mecanum_controller/reference")]
        
    )
    return LaunchDescription(
        [   use_sim_time_arg,     
            joint_state_broadcaster_spawner,         
            youbot_controller,
            arm_controller,
            gripper_controller,
            odom_tf,
            joy_node,
            joy_teleop,
            twist_mux_launch,
            twist_stamper
        ]
    )