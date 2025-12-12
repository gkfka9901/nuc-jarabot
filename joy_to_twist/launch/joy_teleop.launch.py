from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 조이스틱 입력 노드
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'dev': '/dev/input/js0'}]
        ),

        # Joy → Twist 변환 노드
        Node(
            package='joy_to_twist',
            executable='joy_to_twist',
            name='joy_to_twist_node'
        )
    ])
