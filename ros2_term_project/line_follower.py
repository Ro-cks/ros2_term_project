import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from ros2_term_project.qos import START_CAR_QOS
from ros2_term_project.stopLine_tracker import StopLineTracker
from sensor_msgs.msg import Image
from std_msgs.msg import String
from .line_tracker import LineTracker
import cv_bridge

# 정지선 처리 상태
DRIVING = 'driving'                  # 정상 주행, 정지선 감지 시 정지
STOPPED_AT_LINE = 'stopped_at_line'  # 정지선 앞에서 정지 중 (stop_duration 동안)
LEAVING_LINE = 'leaving_line'        # 재출발 후 정지선을 벗어나는 중, 정지선 무시


class LineFollower(Node):
    """차선 추종 + 정지선 정지 + 장애물 정지를 담당하고 vel_info로 속도를 발행한다.

    차량 속도 명령은 이 노드 -> controller -> /{car}/cmd_demo 경로 하나로만 나간다.
    """

    def __init__(self, line_tracker: LineTracker, stop_line_tracker: StopLineTracker):
        super().__init__('line_follower')

        self.line_tracker = line_tracker
        self.stop_line_tracker = stop_line_tracker
        self.bridge = cv_bridge.CvBridge()

        self.car = None
        self.image_subscription_ = None
        self.obstacle_subscription = None
        # 지정된 차량 정보를 받아올 subscription
        self.car_info_subscription_ = self.create_subscription(
            String,
            'start_car',
            self.car_info_listener_callback,
            START_CAR_QOS
        )

        self.vel_info_publisher = self.create_publisher(
            Twist,
            "vel_info",
            10
        )

        # 정지선
        self.stop_line_state = DRIVING
        self.stop_duration = 5.0  # 정지선 감지 시 정지 시간 (s)
        self.stop_timer = None
        # 재출발 후 정지선이 이 프레임 수만큼 연속으로 안 보이면 다시 감지를 켠다
        self.stop_line_clear_frames = 5
        self.clear_frame_count = 0

        # 장애물 (히스테리시스: 6m 안이면 정지, 7m 넘게 멀어지거나 사라지면 재출발)
        self.obstacle_detected = False
        self.obstacle_stop_distance = 6.0  # 장애물 정지 거리 (m)
        self.obstacle_resume_distance = 7.0  # 장애물 재출발 거리 (m)

    def car_info_listener_callback(self, msg: String):
        # 같은 메시지를 여러 번 받아도 subscription을 중복 생성하지 않는다.
        if self.car is not None:
            if msg.data != self.car:
                self.get_logger().warn(
                    '이미 "%s" 차량을 주행 중이라 "%s"는 무시합니다.' % (self.car, msg.data))
            return

        self.car = msg.data
        self.get_logger().info("car name : %s" % self.car)
        self.image_subscription_ = self.create_subscription(
            Image,
            f'/{self.car}/{self.car}_camera/image_raw',
            self.image_callback,
            10)

        # 장애물 감지 상태를 구독
        self.obstacle_subscription = self.create_subscription(
            String,
            f'/{self.car}/obstacle_status',
            self.obstacle_callback,
            10
        )

    def obstacle_callback(self, msg: String):
        """장애물 거리 메시지('distance:<m>', 없으면 'distance:inf')를 처리하는 콜백"""
        if not msg.data.startswith('distance:'):
            return
        try:
            distance = float(msg.data.split(':', 1)[1])
        except ValueError:
            self.get_logger().error("거리 정보 처리 중 오류 발생: %s" % msg.data)
            return

        if not self.obstacle_detected and distance < self.obstacle_stop_distance:
            # 안전거리 내에 장애물이 있으면 정지 (장애물이 사라질 때까지 유지)
            self.obstacle_detected = True
            self.publish_stop()
            self.get_logger().info(f"장애물 감지 (거리: {distance}m): 차량 정지")
        elif self.obstacle_detected and distance > self.obstacle_resume_distance:
            # 충분히 멀어지거나 사라지면 주행 재개
            self.obstacle_detected = False
            self.get_logger().info(f"안전거리 확보 (거리: {distance}m): 주행 재개")

    def image_callback(self, image: Image):
        img = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')

        self.stop_line_tracker.process(img)
        stop_line_detected = self.stop_line_tracker.stop_line_detected

        # 장애물이 있거나 정지선 앞에서 대기 중이면 계속 정지 명령을 보낸다
        if self.obstacle_detected or self.stop_line_state == STOPPED_AT_LINE:
            self.publish_stop()
            return

        # 정지선이 감지되면 차량을 정지
        if self.stop_line_state == DRIVING and stop_line_detected:
            self.get_logger().info("Stop line detected! Stopping the car.")
            self.stop_at_line()
            return

        # 재출발 직후에는 방금 멈췄던 정지선이 아직 보이므로 벗어날 때까지 무시
        if self.stop_line_state == LEAVING_LINE:
            if stop_line_detected:
                self.clear_frame_count = 0
            else:
                self.clear_frame_count += 1
                if self.clear_frame_count >= self.stop_line_clear_frames:
                    self.stop_line_state = DRIVING
                    self.get_logger().info("Passed the stop line. Stop line detection re-armed.")

        # 정상적인 주행
        self.line_tracker.process(img)
        twist = Twist()
        twist.angular.z = (-1) * self.line_tracker.delta / 300
        if abs(twist.angular.z) > 0.15:  # 회전 값이 크면 속도를 줄임
            twist.linear.x = 3.0
        else:
            twist.linear.x = 6.0

        self.vel_info_publisher.publish(twist)

    def publish_stop(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.vel_info_publisher.publish(twist)

    def stop_at_line(self):
        """차량을 정지시키고 stop_duration 후에 다시 출발하게 설정"""
        self.stop_line_state = STOPPED_AT_LINE
        self.publish_stop()
        self.get_logger().info("Publishing stop command.")
        self.stop_timer = self.create_timer(self.stop_duration, self.leave_stop_line)

    def leave_stop_line(self):
        # 일회성 타이머이므로 한 번 실행되면 제거
        if self.stop_timer is not None:
            self.stop_timer.cancel()
            self.destroy_timer(self.stop_timer)
            self.stop_timer = None

        self.get_logger().info("Resuming driving.")
        self.stop_line_state = LEAVING_LINE
        self.clear_frame_count = 0


def main(args=None):
    rclpy.init(args=args)

    tracker = LineTracker()
    stop_line_tracker = StopLineTracker()
    follower = LineFollower(tracker, stop_line_tracker)

    rclpy.spin(follower)

    follower.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
