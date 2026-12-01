"""장애물 정지 지연 시간 벤치마크.

Gazebo 없이 가짜 카메라 영상과 LiDAR 스캔을 발행하고,
"장애물이 있는 스캔을 발행한 순간"부터 "/{car}/cmd_demo에 정지 명령(linear.x == 0)이
나온 순간"까지의 시간을 잰다.

측정 경로: latency_benchmark -> lidar_obstacle_avoidance -> line_follower -> controller -> latency_benchmark

반복 순서
1. 차량이 주행 중(linear.x > 0)인 것을 확인
2. 임의의 시간(카메라 프레임과의 위상을 섞기 위해) 뒤 장애물 스캔 발행 -> 시간 기록
3. 정지 명령을 받으면 지연 시간 기록, 스캔을 다시 비움
4. 주행이 재개되면 다음 회차
"""
import csv
import math
import os
import random
import statistics
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from ros2_term_project.qos import START_CAR_QOS

IMG_W, IMG_H = 640, 480
SCAN_SAMPLES = 320


def make_road_image() -> Image:
    """회색 도로 위에 흰색 차선 두 개가 있는 640x480 bgr8 영상 (정지선 없음)"""
    img = np.full((IMG_H, IMG_W, 3), 60, dtype=np.uint8)
    img[:, 170:182] = 255
    img[:, 450:462] = 255
    msg = Image()
    msg.height, msg.width = IMG_H, IMG_W
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = IMG_W * 3
    msg.data = img.tobytes()
    return msg


def make_scan(obstacle_distance: float) -> LaserScan:
    """obstacle_distance가 inf면 빈 스캔, 아니면 정면 20개 빔에 장애물"""
    msg = LaserScan()
    msg.angle_min, msg.angle_max = -1.0, 1.0
    msg.angle_increment = 2.0 / (SCAN_SAMPLES - 1)
    msg.range_min, msg.range_max = 0.08, 8.0
    ranges = [math.inf] * SCAN_SAMPLES
    if math.isfinite(obstacle_distance):
        center = SCAN_SAMPLES // 2
        for i in range(center - 10, center + 10):
            ranges[i] = obstacle_distance
    msg.ranges = ranges
    return msg


class LatencyBenchmark(Node):

    def __init__(self):
        super().__init__('latency_benchmark')
        self.car = self.declare_parameter('car', 'PR001').value
        self.trials = self.declare_parameter('trials', 50).value
        self.image_rate = self.declare_parameter('image_rate', 10.0).value
        self.scan_rate = self.declare_parameter('scan_rate', 5.0).value
        self.obstacle_distance = self.declare_parameter('obstacle_distance', 3.0).value
        self.trial_timeout = self.declare_parameter('trial_timeout', 3.0).value
        self.label = self.declare_parameter('label', '').value
        self.summary_csv = self.declare_parameter('summary_csv', '').value

        self.lock = threading.Lock()
        self.state = 'wait_drive'
        self.arm_time = 0.0
        self.t0 = 0.0
        self.latencies_ms = []
        self.timeouts = 0
        self.done = False

        self.image_msg = make_road_image()
        self.clear_scan = make_scan(math.inf)
        self.obstacle_scan = make_scan(self.obstacle_distance)

        # 발행 타이머와 수신 콜백을 다른 그룹에 둬서 서로 막지 않게 한다
        image_group = MutuallyExclusiveCallbackGroup()
        scan_group = MutuallyExclusiveCallbackGroup()
        cmd_group = MutuallyExclusiveCallbackGroup()

        self.start_pub = self.create_publisher(String, 'start_car', START_CAR_QOS)
        self.image_pub = self.create_publisher(Image, f'/{self.car}/{self.car}_camera/image_raw', 10)
        self.scan_pub = self.create_publisher(LaserScan, f'/{self.car}/scan', 10)
        self.cmd_sub = self.create_subscription(
            Twist, f'/{self.car}/cmd_demo', self.cmd_callback, 10, callback_group=cmd_group)

        self.create_timer(1.0 / self.image_rate, self.publish_image, callback_group=image_group)
        self.create_timer(1.0 / self.scan_rate, self.publish_scan, callback_group=scan_group)

        msg = String()
        msg.data = self.car
        self.start_pub.publish(msg)
        self.get_logger().info(
            f'벤치마크 시작: trials={self.trials}, image_rate={self.image_rate}Hz, '
            f'scan_rate={self.scan_rate}Hz, label="{self.label}"')

    def publish_image(self):
        self.image_msg.header.stamp = self.get_clock().now().to_msg()
        self.image_pub.publish(self.image_msg)

    def publish_scan(self):
        with self.lock:
            now = time.perf_counter()
            if self.state == 'armed' and now >= self.arm_time:
                self.state = 'wait_stop'
                self.t0 = time.perf_counter()
                self.scan_pub.publish(self.obstacle_scan)
                return
            if self.state == 'wait_stop':
                if now - self.t0 > self.trial_timeout:
                    self.timeouts += 1
                    self.get_logger().warn('정지 명령을 받지 못함 (timeout)')
                    self.state = 'wait_drive'
                    self.scan_pub.publish(self.clear_scan)
                else:
                    self.scan_pub.publish(self.obstacle_scan)
                return
        self.scan_pub.publish(self.clear_scan)

    def cmd_callback(self, msg: Twist):
        t = time.perf_counter()
        with self.lock:
            if self.state == 'wait_stop' and msg.linear.x == 0.0:
                latency = (t - self.t0) * 1000.0
                self.latencies_ms.append(latency)
                n = len(self.latencies_ms)
                self.get_logger().info(f'[{n}/{self.trials}] 정지 지연 {latency:.2f} ms')
                self.state = 'wait_drive'
                if n + self.timeouts >= self.trials:
                    self.finish()
            elif self.state == 'wait_drive' and msg.linear.x > 0.0:
                # 주행 재개 확인 -> 임의의 시간 뒤 장애물 발생 (카메라 프레임과의 위상을 섞음)
                self.state = 'armed'
                self.arm_time = t + random.uniform(0.3, 1.0)

    def finish(self):
        self.done = True
        lat = sorted(self.latencies_ms)
        if not lat:
            self.get_logger().error('측정값이 없습니다.')
            return
        summary = {
            'label': self.label,
            'n': len(lat),
            'timeouts': self.timeouts,
            'mean_ms': statistics.mean(lat),
            'p50_ms': statistics.median(lat),
            'p95_ms': lat[min(len(lat) - 1, int(round(0.95 * (len(lat) - 1))))],
            'max_ms': lat[-1],
        }
        self.get_logger().info(
            '결과 [{label}] n={n} timeouts={timeouts} mean={mean_ms:.2f}ms '
            'p50={p50_ms:.2f}ms p95={p95_ms:.2f}ms max={max_ms:.2f}ms'.format(**summary))

        if self.summary_csv:
            new_file = not os.path.exists(self.summary_csv)
            with open(self.summary_csv, 'a', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=list(summary.keys()))
                if new_file:
                    writer.writeheader()
                writer.writerow({k: (f'{v:.2f}' if isinstance(v, float) else v)
                                 for k, v in summary.items()})


def main(args=None):
    rclpy.init(args=args)
    node = LatencyBenchmark()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.done:
            executor.spin_once(timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    executor.shutdown()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
