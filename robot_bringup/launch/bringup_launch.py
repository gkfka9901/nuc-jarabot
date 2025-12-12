import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_ros.actions


def generate_launch_description():
    robot_bringup_dir = get_package_share_directory('robot_bringup')

    urdf_file = os.path.join(robot_bringup_dir, 'urdf', 'jara_bot.urdf')
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    rsp = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[{'robot_description': robot_desc}]
    )

    sllidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('sllidar_ros2'),
                'launch',
                'sllidar_a2m7_launch.py'
            )
        )
    )

    spatial = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                robot_bringup_dir,
                'launch',
                'sensors',
                'spatial_launch.py'
            )
        )
    )
    
    motor_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('motor_controller'),
                'launch',
                'motor_controller_launch.py'
            )
        )
    )
    
    rf2o = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rf2o_laser_odometry'),
                'launch',
                'rf2o_laser_odometry.launch.py'
            )
        )
    )
    
    robot_localization = launch_ros.actions.Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(robot_bringup_dir, 'params', 'localization', 'ekf.yaml')],
        remappings=[("odometry/filtered", "odom")]
    )
    
    imu_filter = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                robot_bringup_dir,
                'launch',
                'sensors',
                'imu_filter_launch.py'
            )
        )
    )

    return LaunchDescription([
        rsp,
        sllidar,
        spatial,
        motor_controller,
        rf2o,
        robot_localization,
        imu_filter
    ])
