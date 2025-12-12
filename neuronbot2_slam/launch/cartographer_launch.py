import os
from  ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition


def generate_launch_description():
    # LaunchConfiguration 설정(런치 파일에서 쓸 수 있는 변수)
    ## 시뮬 시간 쓸지
    use_sim_time = LaunchConfiguration('use_sim_time', default='False')
    ## Cartographer 설정 파일 폴더 경로
    cartographer_config_dir = LaunchConfiguration('cartographer_config_dir',
        default=os.path.join(get_package_share_directory('neuronbot2_slam') , 'config'))
    ## Cartographer 설정 lua 파일명
    configuration_basename = LaunchConfiguration('configuration_basename', default='cartographer.lua')
    ## occupancy grid 해상도(m/셀)
    resolution = LaunchConfiguration('resolution', default='0.05')
    ## 맵을 퍼블리시 하는 주기(초)
    publish_period_sec = LaunchConfiguration('publish_period_sec', default='0.5')
    ## RViz 레이아웃 파일 경로
    rviz_config_dir = os.path.join(get_package_share_directory('neuronbot2_slam'), 
                                   'rviz',
                                   'slam.rviz') # rviz 레이아웃 변경 가능


    return LaunchDescription([
        # 런치 파일에 인자 등록
        ## 등록하면 ros2 launch 실행 시 해당 인자에서 명령어 변경 가능(ex. open_rviz:=true resolutio:=0.1)
        DeclareLaunchArgument(
            'open_rviz',
            default_value='false',
            description='open rviz'),

        DeclareLaunchArgument(
            'cartographer_config_dir',
            default_value=cartographer_config_dir,
            description='Full path to config file to load'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value=configuration_basename,
            description='Name of lua file for cartographer'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true'),
        DeclareLaunchArgument(
            'resolution',
            default_value=resolution,
            description='Resolution of a grid cell in the published occupancy grid'),
        DeclareLaunchArgument(
            'publish_period_sec',
            default_value=publish_period_sec,
            description='OccupancyGrid publishing period'),

        # Cartographer SLAM 노드
        ## cartographer_node 실행
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                '-configuration_directory', cartographer_config_dir,
                '-configuration_basename', configuration_basename]),

        # Occupancy Grid 변환 노드
        ## Cartographer 내부 SLAM 데이터를 2D occupancy grid(지도) 형태로 변환해 퍼블리시
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='occupancy_grid_node',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-resolution', resolution, '-publish_period_sec', publish_period_sec]),

        # RViz2(조건부 실행)
        ## open_rviz가 true일 때만 실행
        ## -d slam.rviz 레이아웃을 사용해서 RViz2를 띄움
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration("open_rviz")),
            output='screen'),
    ])
