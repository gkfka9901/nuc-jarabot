import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

class JoyToTwist(Node):
    def __init__(self):
        super().__init__('joy_to_twist')
        # /joy 토픽 구독, joy 메시지 들어오면 joy_callback 함수 실행
        self.sub = self.create_subscription(Joy, '/joy', self.joy_callback, 10)
        # /cmd_vel 토픽으로 Twist 메시지 발행
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 속도 제한값 설정
        self.max_linear = 0.5   # 최대 속도 (m/s)
        self.max_angular = 1.0  # 최대 회전 속도 (rad/s)

        # 속도 조정 스텝
        self.linear_step = 0.1
        self.angular_step = 0.1

    # 조이스틱 입력 처리
    def joy_callback(self, msg: Joy):
        # 버튼 입력으로 속도 조절
        if msg.buttons[4]:  # Y
            self.max_linear += self.linear_step
        if msg.buttons[0]:  # A
            self.max_linear = max(0.0, self.max_linear - self.linear_step)
        if msg.buttons[1]:  # B
            self.max_angular += self.angular_step
        if msg.buttons[3]:  # X
            self.max_angular = max(0.0, self.max_angular - self.angular_step)

        # 왼쪽 스틱 -> 전/후진, 오른쪽 스틱 -> 회전
        twist = Twist()
        twist.linear.x = msg.axes[1] * self.max_linear   # 앞뒤
        twist.angular.z = msg.axes[2] * self.max_angular # 좌우 회전


        self.pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)   # ROS2 초기화
    node = JoyToTwist()     # 노드 생성
    rclpy.spin(node)        # 노드 실행 (콜백 반복)
    node.destroy_node()     # 종료 시 노드 삭제
    rclpy.shutdown()        # ROS2 종료

if __name__ == '__main__':
    main()
