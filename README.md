# ros2_term_project

ROS 2와 Gazebo(Classic)로 만든 **자율주행 차량 시뮬레이션** 텀 프로젝트입니다.
Prius 차량이 카메라로 차선을 따라 달리고, 정지선에서 잠깐 멈췄다 다시 출발하며, LiDAR로 장애물(움직이는 박스, 보행자)을 감지하면 정지합니다.

## 주요 기능

| 기능 | 설명 | 관련 파일 |
| --- | --- | --- |
| 차선 추종 | 카메라 이미지에서 흰색 차선을 찾아 중앙과의 오차로 조향 | `line_tracker.py`, `line_follower.py` |
| 정지선 정지 | 정지선을 감지하면 5초 정지 후 출발 | `stopLine_tracker.py`, `line_follower.py` |
| 장애물 정지 | LiDAR로 6 m 안에 장애물이 있으면 정지, 7 m 넘게 멀어지거나 사라지면 출발 | `lidar_obstacle_avoidance.py`, `line_follower.py` |
| 움직이는 장애물 | 박스가 트랙을 가로질러 왕복 | `box_spawn.py`, `teleop_manager.py` |
| 시뮬레이션 월드 | 트랙, 정지선, 언덕, 걷는 보행자 | `worlds/car_track.world`, `models/hill/` |

## 실행 환경

- Ubuntu 20.04 + **ROS 2 Foxy**
- **Gazebo Classic 11** + `gazebo_ros_pkgs`
- `opencv-python`, `numpy`, `cv_bridge`, `tf_transformations`
- GUI 환경 (OpenCV 디버그 창을 띄움)

```bash
sudo apt install ros-foxy-gazebo-ros-pkgs ros-foxy-cv-bridge ros-foxy-tf-transformations
```

```bash
pip3 install transforms3d opencv-python numpy
```

## 빌드

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
```

```bash
git clone https://github.com/Ro-cks/ros2_term_project.git
```

```bash
cd ~/ros2_ws && colcon build --packages-select ros2_term_project
```

```bash
source ~/ros2_ws/install/setup.bash
```

월드에서 쓰는 언덕 모델(`models/hill`)을 Gazebo가 찾을 수 있도록 경로를 추가합니다.

```bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/ros2_ws/src/ros2_term_project/models
```

## 실행

```bash
ros2 launch ros2_term_project car_sim.launch.py
```

런치 파일은 Gazebo를 띄우고 차량(`PR001`)과 장애물 박스를 생성한 뒤, 모든 주행 노드를 실행합니다. 마지막으로 `starter`가 차량 이름을 알리면 주행이 시작됩니다.

## 시스템 구조

```mermaid
flowchart LR
    starter[starter] -- "start_car (String)" --> controller
    starter -- start_car --> line_follower
    starter -- start_car --> lidar[lidar_obstacle_avoidance]

    cam[/"/PR001/PR001_camera/image_raw"/] --> line_follower
    scan[/"/PR001/scan"/] --> lidar
    lidar -- "/PR001/obstacle_status" --> line_follower
    line_follower -- "vel_info (Twist)" --> controller
    controller -- "/PR001/cmd_demo" --> car[(Prius PR001)]

    odom[/"/demo/odom_demo"/] --> teleop[teleop_manager]
    teleop -- "/demo/cmd_demo" --> box[(장애물 박스)]
```

| 노드 | 역할 |
| --- | --- |
| `spawn_prius` | 카메라·LiDAR를 단 Prius(`worlds/model.sdf`)를 생성 |
| `box_spawn` | 장애물 박스(`worlds/box.sdf`)를 생성 |
| `starter` | 주행할 차량 이름(`PR001`)을 `start_car` 토픽으로 알림 |
| `controller` | 5초 대기 후 출발시키고, `line_follower`의 속도 명령을 차량에 전달 |
| `line_follower` | 차선 추종, 정지선 정지, 장애물 정지를 판단해 속도 명령 발행 |
| `lidar_obstacle_avoidance` | 가장 가까운 장애물까지의 거리를 발행 |
| `teleop_manager` | 박스를 y = -63 ↔ -77 사이에서 왕복시킴 |

### 동시성 구조

`line_follower`는 `MultiThreadedExecutor`와 콜백 그룹 두 개로 동작합니다.

- **영상 그룹:** 카메라 콜백 (영상 처리)
- **제어 그룹:** 장애물 콜백, 정지선 타이머

두 그룹이 다른 스레드에서 돌기 때문에, 영상 처리 중에도 장애물 메시지를 바로 처리합니다. 판단과 명령 발행은 같은 락 안에서 해서, 정지 명령을 주행 명령이 덮어쓰지 않습니다. OpenCV 창은 메인 스레드에서만 그립니다.

## 지연 시간 벤치마크

Gazebo 없이 가짜 카메라와 LiDAR 데이터를 보내서, 장애물 스캔을 발행한 순간부터 `cmd_demo`에 정지 명령이 나올 때까지의 시간을 잽니다.

```bash
ros2 launch ros2_term_project latency_benchmark.launch.py executor:=multi
```

실행기(`single`/`multi`)와 영상 처리 부하(`extra_processing_ms`)를 바꿔 가며 전부 측정하고, 결과를 CSV로 저장합니다.

```bash
./scripts/run_latency_matrix.sh latency_results.csv 50
```

## 주요 파라미터

| 값 | 위치 | 의미 |
| --- | --- | --- |
| 흰색 HSV `[0,0,200]~[180,30,255]` | `line_tracker.py`, `stopLine_tracker.py` | 차선/정지선 색 범위 |
| `stop_duration = 5.0` s | `line_follower.py` | 정지선 정지 시간 |
| `obstacle_stop_distance = 6.0` m | `line_follower.py` | 장애물 정지 거리 |
| `obstacle_resume_distance = 7.0` m | `line_follower.py` | 장애물 재출발 거리 |
| `START_DELAY = 5.0` s | `car_controller.py` | 출발 전 대기 시간 |
| `max_speed = 6`, `max_steer = 0.6458` | `worlds/model.sdf` | 차량 최대 속도/조향각 |

## 디렉터리 구조

```
ros2_term_project/
├── launch/                    # 시뮬레이션, 벤치마크 런치
├── ros2_term_project/         # 노드 소스 코드
├── worlds/                    # 월드, 차량·박스 모델, 트랙 텍스처
├── models/hill/               # 언덕 모델
├── scripts/                   # 지연 시간 측정 스크립트
└── test/                      # 린트 테스트
```
