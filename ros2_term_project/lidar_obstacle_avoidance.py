import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from ros2_term_project import line_follower
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import math

from ros2_term_project.qos import START_CAR_QOS


class LidarObstacleAvoidance(Node):
    def __init__(self):
        try:
            super().__init__('lidar_obstacle_avoidance')

            # QoS 설정을 SYSTEM_DEFAULT로 지정
            self.qos_profile = QoSProfile(depth=10)
            # 지정된 차량 정보를 받아올 subscription
            self.car = None
            self.car_info_subscription_ = self.create_subscription(
                String,
                'start_car',
                self.car_info_listener_callback,
                START_CAR_QOS
            )

            # Lidar 데이터를 구독하여 장애물 감지를 위한 subscription 생성
            self.lidar_subscription = None

            self.get_logger().info('Lidar 구독자가 생성되었습니다.')

            self.min_safe_distance = 8.0  # 이 거리 안에 물체가 있으면 '감지'로 로그 출력
            self.min_valid_distance = 0.4  # 이보다 가까운 값은 지면/차체로 보고 무시
            self.obstacle_detected = False

            # 상태 체크를 위한 타이머 추가
            self.status_timer = self.create_timer(1.0, self.status_check)

            # 차선 감지와 정지선 감지를 위한 publisher 생성
            self.pause_publisher = self.create_publisher(String, f'/PR001/pause_lane_following', self.qos_profile)

            # 장애물 상태를 알리는 publisher 추가
            self.obstacle_publisher = None

            self.get_logger().info('LidarObstacleAvoidance 노드가 성공적으로 초기화되었습니다.')

        except Exception as e:
            print(f'노드 초기화 중 오류 발생: {e}')

    def car_info_listener_callback(self, msg: String):
        # 같은 메시지를 여러 번 받아도 publisher/subscription을 중복 생성하지 않는다.
        if self.car is not None:
            if msg.data != self.car:
                self.get_logger().warn(
                    f'이미 "{self.car}" 차량을 감시 중이라 "{msg.data}"는 무시합니다.')
            return

        self.car = msg.data
        # 장애물 상태를 알리는 publisher 추가
        # (차량 속도 명령은 line_follower -> controller 경로 하나로만 보낸다)
        self.obstacle_publisher = self.create_publisher(
            String,
            f'/{self.car}/obstacle_status',
            10
        )
        # Lidar 데이터를 구독하여 장애물 감지를 위한 subscription 생성
        self.lidar_subscription = self.create_subscription(
            LaserScan,
            f'/{self.car}/scan',  # 실제 토픽 이름으로 수정
            self.lidar_callback,
            self.qos_profile
        )

    def lidar_callback(self, msg):
        """스캔마다 가장 가까운 거리를 /{car}/obstacle_status로 발행한다.

        정지/재출발 판단은 line_follower가 이 값으로 한다.
        아무것도 감지되지 않으면 'distance:inf'를 보내 장애물이 사라졌음을 알린다.
        """
        try:
            # Lidar 데이터에서 가장 가까운 거리 탐색
            valid_ranges = [r for r in msg.ranges if not math.isinf(r) and not math.isnan(r) and r > 0.1]

            if len(valid_ranges) > 0:
                min_distance = min(valid_ranges)
            else:  # 아무것도 인식되지 않음
                min_distance = math.inf

            # 0.4m 미만은 지면/차체로 보고 이번 스캔을 무시 (기존 동작 유지)
            if min_distance < self.min_valid_distance:
                return

            status_msg = String()
            status_msg.data = f'distance:{min_distance}'
            self.obstacle_publisher.publish(status_msg)

            # 상태가 바뀔 때만 로그 출력
            detected = min_distance < self.min_safe_distance
            if detected and not self.obstacle_detected:
                self.get_logger().info(f'장애물 감지! 최소 거리: {min_distance}m')
            elif not detected and self.obstacle_detected:
                self.get_logger().info('장애물이 더 이상 감지되지 않음.')
            self.obstacle_detected = detected

        except Exception as e:
            self.get_logger().error(f'Lidar 데이터 처리 중 오류 발생: {e}')

    def publish_pause(self, pause):
        try:
            pause_msg = String()
            pause_msg.data = 'pause' if pause else 'resume'
            self.pause_publisher.publish(pause_msg)
            self.get_logger().info(f'차선 감지 및 정지선 감지 제어 신호 발행: {pause_msg.data}')
        except Exception as e:
            self.get_logger().error(f'차선 감지 제어 신호 발행 중 오류 발생: {e}')

    def status_check(self):
        # 상태 확인 로그를 출력하여 노드가 정상 작동 중인지 확인
        self.get_logger().info('노드 상태 점검 중...')


def main(args=None):
    rclpy.init(args=args)

    try:
        lidar_obstacle_avoidance = LidarObstacleAvoidance()
        rclpy.spin(lidar_obstacle_avoidance)
    except Exception as e:
        print(f"노드 실행 중 오류 발생: {e}")
    finally:
        if 'lidar_obstacle_avoidance' in locals():
            lidar_obstacle_avoidance.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()