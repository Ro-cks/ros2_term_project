#!/usr/bin/env python3
"""장애물 정지 지연 시간 벤치마크 (Gazebo 없이 실행)

예)
  ros2 launch ros2_term_project latency_benchmark.launch.py executor:=single
  ros2 launch ros2_term_project latency_benchmark.launch.py executor:=multi extra_processing_ms:=50
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = {
        'executor': ('multi', 'line_follower 실행기: multi 또는 single'),
        'extra_processing_ms': ('0.0', '영상 처리에 더할 인위적 부하 (ms)'),
        'image_rate': ('10.0', '가짜 카메라 발행 주기 (Hz)'),
        'trials': ('50', '측정 횟수'),
        'label': ('benchmark', '결과에 붙일 이름'),
        'summary_csv': ('', '결과 요약을 덧붙일 CSV 경로 (비우면 저장 안 함)'),
    }
    declares = [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()]
    # 런치 인자는 문자열이라 타입을 명시한다 (예: '50' -> int로 해석되면 double 파라미터와 충돌)
    types = {'executor': str, 'extra_processing_ms': float, 'image_rate': float,
             'trials': int, 'label': str, 'summary_csv': str}
    cfg = {k: ParameterValue(LaunchConfiguration(k), value_type=t) for k, t in types.items()}

    controller = Node(
        package='ros2_term_project', executable='controller', name='controller',
        parameters=[{'start_delay': 0.0, 'kickoff_duration': 0.0}])

    line_follower = Node(
        package='ros2_term_project', executable='line_follower', name='line_follower',
        parameters=[{
            'executor': cfg['executor'],
            'show_debug': False,
            'extra_processing_ms': cfg['extra_processing_ms'],
        }])

    lidar = Node(
        package='ros2_term_project', executable='lidar_obstacle_avoidance',
        name='lidar_obstacle_avoidance')

    benchmark = Node(
        package='ros2_term_project', executable='latency_benchmark', name='latency_benchmark',
        output='screen',
        parameters=[{
            'trials': cfg['trials'],
            'image_rate': cfg['image_rate'],
            'label': cfg['label'],
            'summary_csv': cfg['summary_csv'],
        }])

    # 벤치마크가 끝나면 전체 종료
    shutdown_on_exit = RegisterEventHandler(OnProcessExit(
        target_action=benchmark, on_exit=[EmitEvent(event=Shutdown())]))

    return LaunchDescription(declares + [controller, line_follower, lidar, benchmark, shutdown_on_exit])
