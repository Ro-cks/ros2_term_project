import sys

import rclpy
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String

from ros2_term_project.qos import START_CAR_QOS

VALID_CARS = ('PR001', 'PR002')


class CarStarter(Node):

    def __init__(self, car: str):
        super().__init__('starter')
        # 지정된 차량 정보를 전달하는 publisher.
        # TRANSIENT_LOCAL QoS라서 이 노드가 살아 있는 동안에는
        # 나중에 구독을 시작한 노드도 마지막 메시지를 받는다.
        self.car_info_publisher_ = self.create_publisher(String, 'start_car', START_CAR_QOS)
        self.car = car

        msg = String()
        msg.data = self.car
        self.car_info_publisher_.publish(msg)
        self.get_logger().info('Publishing: "%s"' % msg.data)


def main(args=None):
    rclpy.init(args=args)

    cli_args = remove_ros_args(args=sys.argv)[1:]
    car = cli_args[0] if cli_args else None

    # 지정된 차량 정보가 올바른지 확인
    if car not in VALID_CARS:
        logger = get_logger('starter')
        logger.error('"%s": 해당 차량이 존재하지 않습니다. (가능한 값: %s)'
                     % (car, ', '.join(VALID_CARS)))
        rclpy.shutdown()
        sys.exit(1)

    starter = CarStarter(car)

    # 메시지를 보관하려면 노드가 계속 살아 있어야 한다.
    try:
        rclpy.spin(starter)
    except KeyboardInterrupt:
        pass

    starter.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
