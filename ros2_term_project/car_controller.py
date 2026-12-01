import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from ros2_term_project.qos import START_CAR_QOS


class Controller(Node):
    """line_follower가 계산한 속도(vel_info)를 차량(/{car}/cmd_demo)으로 전달하는 노드.

    상태: idle(차량 미지정) -> warmup(출발 대기) -> kickoff(저속 출발) -> running(전달)
    콜백 안에서 sleep하지 않고 타이머로 단계를 넘기므로 실행기가 막히지 않는다.
    """

    KICKOFF_SPEED = 2.0  # 저속 출발 속도 (m/s)
    KICKOFF_RATE = 10.0  # 저속 출발 명령 발행 주기 (Hz)

    def __init__(self):
        super().__init__('controller')
        # 차량 지정 후 출발까지 대기 시간 (s), 저속 출발 시간 (s)
        self.start_delay = self.declare_parameter('start_delay', 5.0).value
        self.kickoff_duration = self.declare_parameter('kickoff_duration', 2.0).value
        # 초기화
        self.car = None
        self.state = 'idle'
        self.twist_publisher_ = None
        self.start_timer = None
        self.kickoff_timer = None
        self.kickoff_end_timer = None

        # 지정된 차량 정보를 받아올 subscription
        self.car_info_subscription_ = self.create_subscription(
            String,
            'start_car',
            self.car_info_listener_callback,
            START_CAR_QOS)

        self.vel_info_subscription = self.create_subscription(
            Twist,
            'vel_info',
            self.vel_info_listener_callback,
            10
        )

    def car_info_listener_callback(self, msg: String):
        # 같은 메시지를 여러 번 받아도 publisher/타이머를 중복 생성하지 않는다.
        if self.car is not None:
            if msg.data != self.car:
                self.get_logger().warn(
                    '이미 "%s" 차량을 제어 중이라 "%s"는 무시합니다.' % (self.car, msg.data))
            return

        # 지정 차량
        self.car = msg.data
        self.get_logger().info('I heard: "%s"' % self.car)

        # 차량에 속도 정보를 전달할 publisher
        self.twist_publisher_ = self.create_publisher(Twist, f'/{self.car}/cmd_demo', 10)

        if self.start_delay <= 0.0:
            self.begin_kickoff()
            return
        self.state = 'warmup'
        self.start_timer = self.create_timer(self.start_delay, self.begin_kickoff)

    def begin_kickoff(self):
        self._destroy_timer('start_timer')
        if self.kickoff_duration <= 0.0:
            self.begin_running()
            return

        # 차량 출발 (저속으로 잠시 직진)
        self.state = 'kickoff'
        self.get_logger().info('차량 출발')
        self.kickoff_timer = self.create_timer(1.0 / self.KICKOFF_RATE, self.publish_kickoff)
        self.kickoff_end_timer = self.create_timer(self.kickoff_duration, self.begin_running)
        self.publish_kickoff()

    def publish_kickoff(self):
        twist = Twist()
        twist.linear.x = self.KICKOFF_SPEED
        self.twist_publisher_.publish(twist)

    def begin_running(self):
        self._destroy_timer('kickoff_timer')
        self._destroy_timer('kickoff_end_timer')
        self.state = 'running'
        self.get_logger().info('line_follower 속도 명령 전달 시작')

    def vel_info_listener_callback(self, twist: Twist):
        # 차량이 지정되기 전이나 출발 단계에서는 명령을 버린다.
        if self.state != 'running':
            return
        self.twist_publisher_.publish(twist)

    def _destroy_timer(self, attr: str):
        timer = getattr(self, attr)
        if timer is not None:
            timer.cancel()
            self.destroy_timer(timer)
            setattr(self, attr, None)


def main(args=None):
    rclpy.init(args=args)

    controller = Controller()

    rclpy.spin(controller)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
