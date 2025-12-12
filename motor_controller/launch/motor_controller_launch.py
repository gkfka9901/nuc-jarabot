import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    param_file = LaunchConfiguration('param_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'param_file',
            default_value=os.path.join(
                get_package_share_directory('motor_controller'),
                'params',
                'motor_controller.yaml')
        ),

        Node(
            package='motor_controller',
            executable='motor_controller',
            name='motor_controller',
            output='screen',
            parameters=[param_file],
            #remappings=[('/odom', '/wheel/odometry')]
        )
    ])
