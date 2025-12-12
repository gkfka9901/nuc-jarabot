from launch import LaunchDescription
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    explore_dir = get_package_share_directory('explore')
#    wm_slam_dir = get_package_share_directory('wm_slam_toolbox_launcher')
#    explore_costmap_dir = get_package_share_directory('explore_costmap')
    warmup_dir = get_package_share_directory('warmup_server')

#    wm_slam_launch_file = os.path.join(wm_slam_dir, 'launch', 'wm_slam_toolbox_manu.launch.py')
    explore_config_file = os.path.join(explore_dir, 'config', 'params_map.yaml')
#    explore_costmap_param_dir = os.path.join(explore_costmap_dir, 'params','explore_costmap.yaml')
    warm_dir = os.path.join(warmup_dir,'params','warmup_server.yaml')


    return LaunchDescription([
#        IncludeLaunchDescription(
#            PythonLaunchDescriptionSource(wm_slam_launch_file),
#        ),
        Node(
            package='warmup_server',
            executable='warmup_server_node',
            parameters=[warm_dir]
        ),
        Node(
            package='explore',
            executable='explore',
            name='explore_node',
            parameters=[explore_config_file]
        ),
#        Node(
#            package='explore_costmap',
#            executable='explore_costmap_node',
#            name='explore_costmap_node',
#            output='screen',
#            parameters=[explore_costmap_param_dir]
#        ),
    ])
