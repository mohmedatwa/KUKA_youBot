#!/usr/bin env python3
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python import get_package_share_directory
import os
from pathlib import Path

def generate_launch_description():
    youbot_description_dir = get_package_share_directory("youbot_description")
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value= os.path.join(youbot_description_dir,"robots","youbot.urdf.xacro"),
        description="Path to robot urdf file"
    )
    x_arg = DeclareLaunchArgument(
        "x",
        default_value="0.0",
        description="Initial X position"
    )

    y_arg = DeclareLaunchArgument(
        "y",
        default_value="0.0",
        description="Initial Y position"
    )
    z_arg = DeclareLaunchArgument(
        "z",
        default_value="0.0",
        description="Initial Z position"
    )

    yaw_arg = DeclareLaunchArgument(
        "yaw",
        default_value="0.0",
        description="Initial yaw angle (radians)"
    )

    robot_description =ParameterValue(Command(["xacro ", LaunchConfiguration("model")]),value_type=str)

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description":robot_description}]
    )
    gazebo_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[
            str(Path(youbot_description_dir).parent.resolve())
            ]
        )
    
    gazebo = IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
                launch_arguments=[
                    ("gz_args", [" -v 4", " -r", " empty.sdf"]
                    )
                ]
             )
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description",
                   "-name", "youbot",
                    "-x", LaunchConfiguration("x"),
                    "-y", LaunchConfiguration("y"),
                    "-z", LaunchConfiguration("z"),
                    "-Y", LaunchConfiguration("yaw"),],
    )

    gz_bridge = Node(
    package="ros_gz_bridge",
    executable="parameter_bridge",
    parameters=[{"config_file": os.path.join(youbot_description_dir,"config","gz_bridge.yaml")}],
    output="screen"
        
    )

    return LaunchDescription([
        x_arg,
        y_arg,
        z_arg,
        yaw_arg,
        model_arg,
        gazebo_resource_path,
        robot_state_pub_node,
        gazebo,
        gz_spawn_entity,
        gz_bridge,
    ])