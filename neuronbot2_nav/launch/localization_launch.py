# 개요
    ## 맵 서버
    ## AMCL
    ## Lifecycle Manager
    ## use_sim_time 지원
    ## 컴포저블 모드  

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # 1. 기본 디렉토리 및 파일 경로 설정
        ## neuronbot2_nav 패키지 내부에서
            ### param 폴더 -> NAV2 파라미터(YAML)
            ### map 폴더 -> 저장된 지도(YAML)
        ## bookstore.yaml 맵 파일을 기본으로 사용
    my_nav_dir = get_package_share_directory('neuronbot2_nav')
    my_param_dir = os.path.join(my_nav_dir, 'param')
    my_param_file = 'neuronbot_params.yaml'
    my_map_dir = os.path.join(my_nav_dir, 'map')
    my_map_file = 'test_room_4_slam3.yaml'

    # 2. 런치 인자로 받을 설정 값
        ## 런치 실행 시 명령어로 바꿀 수 있는 변수들
        ## ex) ~ map:=my_map.yaml use_sim_time:=true
    namespace = LaunchConfiguration('namespace')
    map_yaml_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    container_name = LaunchConfiguration('container_name')
    use_respawn = LaunchConfiguration('use_respawn')

    lifecycle_nodes = ['map_server', 'amcl']
    #lifecycle_nodes = ['map_server']
    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56

    # 3. Remappings(토픽 이름 변경)
        ## /tf -> tf, /tf_static -> tf_static 으로 변경
        ## /tf 등은 절대 경로로 토픽을 사용한다.
        ## 네임스페이스를 적용해 다중 로봇 환경을 만드려면 상대 경로로 변환해야함
            ### 예를 들어, 2대의 로봇을 Gazebo에 스폰하면 같은 /tf 토픽으로 퍼블리시
            ### 리매핑하면 상대경로로 robot1/tf, robot2/tf 로 각각 토픽 분리
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    # 4. 파라미터 파일 재작성
        ## 기존에 준비된 Nav2 파라미터 YAML 파일을 런치 실행 시 동적으로 수정해서 쓰는 기능
        ## YAML 파라미터 파일에서 use_sim_time과 yaml_filename값을 런치 인자로 대체
        ## 이렇게 하면 런치 실행 시 선택한 맵과 시간 모드가 적용됨
        ## 맵 파일(yaml_filename)이나 시뮬레이션 시간(use_sim_time)은 상황에 따라 바뀌므로 파라미터 YAML을 매번 수정하는 대신, 런치에서 바로 바꿔서 쓰기 위함
            ### key:value 에서 key는 YAML 안에 있는 파라미터, value는 런치에서 받아온 LaunchConfiguration 값
            ### 즉, YAML 파일 안에 use_sim_time: 또는 yaml_filename: 이 있으면, 런치 실행 시 여기에서 지정한 값으로 덮어씌움
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'yaml_filename': map_yaml_file}

        ## 원본 YAML 파일을 복사한 뒤 런치 인자 값으로 일부 파라미터를 덮어쓴 새로운 임시 YAML 파일을 만들어서 그걸 각 노드의 parameters에 넣어줌
    configured_params = RewrittenYaml(
        source_file=params_file,    # 원본 YAML 경로
        root_key=namespace,     # 네임스페이스에 맞춰 YAML구조의 최상단 키 설정
        param_rewrites=param_substitutions,     # 아까 만든 치환 규칙
        convert_types=True)     # 문자열 "true" 같은 값도 실제 bool 타입 True로 변환

    # 5. 환경 변수 설정
        ## ROS2 로그 출력을 버퍼링하지 않고 바로 출력하도록 설정
        ## 버퍼링: 출력을 모았다가 한 번에 터미널에 찍힘
    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')
        ## 런치 파일에서 외부로부터 받을 옵션을 정의
        ## 이렇게 선언된 인자는 런치 실행 시 name:=value 형태로 전달할 수 있음
    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=os.path.join(my_map_dir, my_map_file),
        description='[localize] Full path to map yaml file to load')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(my_param_dir, my_param_file),
        description='Full path to the ROS2 parameters file to use')
    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='False',
        description='Use composed bringup if True')

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name', default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.')

    # 6. Localization 노드 실행 방법 (두 가지)
        ## 1) 일반 노드로 실행(use_composition=false)
    load_nodes = GroupAction(
        condition=IfCondition(PythonExpression(['not ', use_composition])),
        actions=[
            ### 지도 데이터 제공(/map 퍼블리시)
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings),
            ### amcl
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                remappings=remappings),
            ### lifecycle_manager
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time},
                            {'autostart': autostart},
                            {'node_names': lifecycle_nodes}])
        ]
    )
        ## 2) 컴포저블 노드로 실행(use_composition=true)
            ### 노드를 같은 프로세스에서 실행 -> 성능 최적화
            ### plugin 형식(nav2_map_server::MapServer 등)으로 불러옴
    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition),
        target_container=container_name,
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_map_server',
                plugin='nav2_map_server::MapServer',
                name='map_server',
                parameters=[configured_params],
                remappings=remappings),
            ComposableNode(
                package='nav2_amcl',
                plugin='nav2_amcl::AmclNode',
                name='amcl',
                parameters=[configured_params],
                remappings=remappings),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_localization',
                parameters=[{'use_sim_time': use_sim_time,
                             'autostart': autostart,
                             'node_names': lifecycle_nodes}]),
        ],
    )
    # 7. 런치 파일 조립
        ## 실행 옵션, 노드, 환경 변수를 LaunchDescription에 추가
        ## 최종적으로 Nav2 Localization이 동작
    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)

    # Add the actions to launch all of the localiztion nodes
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)

    return ld
