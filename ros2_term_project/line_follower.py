import threading
import time

import cv2
import cv_bridge
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from ros2_term_project.line_tracker import LineTracker
from ros2_term_project.qos import START_CAR_QOS
from ros2_term_project.stopLine_tracker import StopLineTracker

# 정지선 처리 상태
DRIVING = 'driving'                  # 정상 주행, 정지선 감지 시 정지
STOPPED_AT_LINE = 'stopped_at_line'  # 정지선 앞에서 정지 중 (stop_duration 동안)
LEAVING_LINE = 'leaving_line'        # 재출발 후 정지선을 벗어나는 중, 정지선 무시


class LineFollower(Node):
    """차선 추종 + 정지선 정지 + 장애물 정지를 담당하고 vel_info로 속도를 발행한다.

    차량 속도 명령은 이 노드 -> controller -> /{car}/cmd_demo 경로 하나로만 나간다.

    동시성 구조 (MultiThreadedExecutor 기준)
    - image_group  : 카메라 콜백 (영상 처리, 무거움)
    - control_group: 장애물 콜백, 정지선 타이머 (가벼움, 빨리 반응해야 함)
    두 그룹은 서로 다른 스레드에서 동시에 실행될 수 있어서, 영상 처리 중에도
    장애물 메시지를 바로 처리한다. 공유 상태는 self.lock으로 보호하고,
    판단과 발행을 같은 락 안에서 해서 "장애물 정지 직후 주행 명령이 덮어쓰는" 일을 막는다.
    """

    def __init__(self, line_tracker: LineTracker, stop_line_tracker: StopLineTracker):
        super().__init__('line_follower')

        # 'multi'(기본) 또는 'single'. 지연 시간 비교용.
        self.declare_parameter('executor', 'multi')
        # OpenCV 디버그 창 표시 여부 (headless 환경이나 벤치마크에서는 false)
        self.declare_parameter('show_debug', True)
        # [실험용] 영상 처리에 인위적인 부하(ms)를 더한다. 더 무거운 인지 모델(예: 딥러닝)을
        # 가정했을 때 실행기 구조에 따라 장애물 반응이 어떻게 달라지는지 보기 위한 값. 기본 0.
        self.extra_processing_ms = self.declare_parameter('extra_processing_ms', 0.0).value

        # 영상 처리 시간 통계 (100프레임마다 로그)
        self.proc_times_ms = []

        self.line_tracker = line_tracker
        self.stop_line_tracker = stop_line_tracker
        self.bridge = cv_bridge.CvBridge()

        self.lock = threading.Lock()
        self.image_group = MutuallyExclusiveCallbackGroup()
        self.control_group = MutuallyExclusiveCallbackGroup()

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
            10,
            callback_group=self.image_group)

        # 장애물 감지 상태를 구독
        self.obstacle_subscription = self.create_subscription(
            String,
            f'/{self.car}/obstacle_status',
            self.obstacle_callback,
            10,
            callback_group=self.control_group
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

        with self.lock:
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
        # 무거운 영상 처리는 락 밖에서 한다 (장애물 콜백을 막지 않도록)
        t_start = time.perf_counter()
        img = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        self.stop_line_tracker.process(img)
        self.line_tracker.process(img)
        stop_line_detected = self.stop_line_tracker.stop_line_detected
        delta = self.line_tracker.delta
        if self.extra_processing_ms > 0.0:
            time.sleep(self.extra_processing_ms / 1000.0)
        self.record_processing_time((time.perf_counter() - t_start) * 1000.0)

        # 판단과 발행은 락 안에서 (장애물 콜백과 순서가 꼬이지 않도록)
        with self.lock:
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
            twist = Twist()
            twist.angular.z = (-1) * delta / 300
            if abs(twist.angular.z) > 0.15:  # 회전 값이 크면 속도를 줄임
                twist.linear.x = 3.0
            else:
                twist.linear.x = 6.0

            self.vel_info_publisher.publish(twist)

    def record_processing_time(self, ms: float):
        self.proc_times_ms.append(ms)
        if len(self.proc_times_ms) >= 100:
            times = self.proc_times_ms
            self.get_logger().info(
                f'영상 처리 시간 (최근 {len(times)}프레임): '
                f'평균 {sum(times) / len(times):.2f} ms, 최대 {max(times):.2f} ms')
            self.proc_times_ms = []

    def publish_stop(self):
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.vel_info_publisher.publish(twist)

    def stop_at_line(self):
        """차량을 정지시키고 stop_duration 후에 다시 출발하게 설정 (self.lock을 잡은 상태에서 호출)"""
        self.stop_line_state = STOPPED_AT_LINE
        self.publish_stop()
        self.get_logger().info("Publishing stop command.")
        self.stop_timer = self.create_timer(
            self.stop_duration, self.leave_stop_line, callback_group=self.control_group)

    def leave_stop_line(self):
        with self.lock:
            # 일회성 타이머이므로 한 번 실행되면 제거
            if self.stop_timer is not None:
                self.stop_timer.cancel()
                self.destroy_timer(self.stop_timer)
                self.stop_timer = None

            self.get_logger().info("Resuming driving.")
            self.stop_line_state = LEAVING_LINE
            self.clear_frame_count = 0

    def debug_images(self):
        images = {}
        images.update(self.stop_line_tracker.debug_images)
        images.update(self.line_tracker.debug_images)
        return images


def show_debug_windows(follower: LineFollower):
    """OpenCV 창은 메인 스레드에서만 그린다 (GUI는 스레드 안전하지 않음)"""
    while rclpy.ok():
        images = follower.debug_images()
        if images:
            for name, img in images.items():
                cv2.imshow(name, img)
            cv2.waitKey(30)
        else:
            time.sleep(0.03)


def main(args=None):
    rclpy.init(args=args)

    tracker = LineTracker()
    stop_line_tracker = StopLineTracker()
    follower = LineFollower(tracker, stop_line_tracker)

    executor_type = follower.get_parameter('executor').value
    show_debug = follower.get_parameter('show_debug').value
    if executor_type == 'single':
        executor = SingleThreadedExecutor()
    else:
        executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(follower)
    follower.get_logger().info(f'executor = {executor_type}, show_debug = {show_debug}')

    try:
        if show_debug:
            # 콜백은 백그라운드 스레드에서, 화면 표시는 메인 스레드에서
            spin_thread = threading.Thread(target=executor.spin, daemon=True)
            spin_thread.start()
            show_debug_windows(follower)
        else:
            executor.spin()
    except KeyboardInterrupt:
        pass

    executor.shutdown()
    follower.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
