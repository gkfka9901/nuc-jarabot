import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    package_name: str = "warmup_server"
    node_name:str = "warmup_server_node"
    launch_name:str = "warmup_launch.py"
    warmup_param_dir = LaunchConfiguration(
        launch_name,
        default=os.path.join(
            get_package_share_directory(package_name),
            'params',
            'warmup_server.yaml'))

    return LaunchDescription([
        DeclareLaunchArgument(
            package_name,
            default_value=warmup_param_dir,
            description='Path to config file for warmup_server'),
        Node(
            package=package_name,
            executable=node_name,
            parameters=[warmup_param_dir]
        ),
    ])