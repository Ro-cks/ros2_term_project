# ros2_term_project

ROS 2와 Gazebo(Classic)로 만든 **자율주행 차량 시뮬레이션** 텀 프로젝트입니다.
Prius 차량이 카메라로 차선을 따라 달리고, 정지선에서 잠깐 멈췄다 다시 출발하며, LiDAR로 장애물(움직이는 박스, 보행자)을 감지하면 정지합니다.

## 주요 기능

| 기능 | 설명 | 관련 파일 |
| --- | --- | --- |
| 차선 추종 | 카메라 이미지에서 흰색 차선을 찾아 중앙과의 오차로 조향값을 계산 | `line_tracker.py`, `line_follower.py` |
| 정지선 정지 | 화면 특정 영역에 큰 흰색 영역이 보이면 정지선으로 판단하고 5초 정지, 정지선을 지나갈 때까지 재감지하지 않음 | `stopLine_tracker.py`, `line_follower.py` |
| 장애물 정지 | LiDAR(전방 약 ±57°, 최대 8 m)로 가장 가까운 거리를 구해 6 m 안이면 정지, 7 m 넘게 멀어지거나 사라지면 재출발 | `lidar_obstacle_avoidance.py`, `line_follower.py` |
| 움직이는 장애물 | 2 m 크기 박스가 트랙을 가로질러 왕복 | `box_spawn.py`, `teleop_manager.py` |
| 시뮬레이션 월드 | 트랙 바닥 텍스처, 정지선, 언덕, 걷는 보행자(actor) | `worlds/car_track.world`, `models/hill/` |

## 실행 환경

- Ubuntu 20.04 + **ROS 2 Foxy** (Python 3.8 기준으로 작성됨)
- **Gazebo Classic 11** 및 `gazebo_ros_pkgs`
- Python 패키지: `opencv-python`(cv2), `numpy`, `cv_bridge`, `tf_transformations`
- Gazebo 모델: `prius_hybrid`, `hokuyo`, `sun`, `ground_plane` (Gazebo 모델 데이터베이스에서 받아옴)
- OpenCV 디버그 창(`cv2.imshow`)을 띄우므로 GUI(디스플레이)가 있는 환경이어야 합니다.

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

> `package.xml`에 `custom_interface` 의존성이 적혀 있지만 코드에서는 사용하지 않습니다. `rosdep install` 시 문제가 되면 해당 줄을 지우세요.

### 언덕 모델 경로 설정

월드 파일이 `model://hill`을 참조하는데, `setup.py`는 `models/` 폴더를 설치하지 않습니다. Gazebo가 언덕 모델을 찾을 수 있도록 경로를 추가해 주세요.

```bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:~/ros2_ws/src/ros2_term_project/models
```

## 실행

```bash
ros2 launch ros2_term_project car_sim.launch.py
```

런치 파일은 다음을 한 번에 실행합니다.

1. `gazebo -s libgazebo_ros_factory.so car_track.world`
2. `spawn_prius` — 차량 `PR001`을 (90, -12) 위치에 생성
3. `box_spawn` — 장애물 박스를 (35, -63) 위치에 생성
4. `controller`, `teleop_manager`, `line_follower`, `lidar_obstacle_avoidance`
5. `starter PR001` — 차량 이름을 `start_car` 토픽으로 알려 주행을 시작시킴

노드를 따로 실행할 수도 있습니다.

```bash
ros2 run ros2_term_project starter PR001
```

## 시스템 구조

모든 주행 노드는 `start_car` 토픽으로 차량 이름(`PR001`)을 받은 뒤에야 해당 차량의 토픽을 구독/발행합니다.
`start_car`는 `TRANSIENT_LOCAL` QoS(ROS 1의 latched 토픽)를 써서, 늦게 뜬 노드도 차량 이름을 받습니다. 같은 메시지를 다시 받아도 무시합니다.

차량 속도 명령은 `line_follower` → `controller` → `/PR001/cmd_demo` **한 경로로만** 나갑니다. LiDAR 노드는 거리만 알려 주고, 정지/재출발 판단은 `line_follower`가 합니다.

```mermaid
flowchart LR
    starter[starter] -- "start_car (String)" --> controller
    starter -- start_car --> line_follower
    starter -- start_car --> lidar[lidar_obstacle_avoidance]

    cam[/"/PR001/PR001_camera/image_raw"/] --> line_follower
    scan[/"/PR001/scan"/] --> lidar
    lidar -- "/PR001/obstacle_status" --> line_follower
    line_follower -- "vel_info (Twist)" --> controller
    controller -- "/PR001/cmd_demo" --> car[(Prius PR001<br/>ackermann drive)]

    odom[/"/demo/odom_demo"/] --> teleop[teleop_manager]
    teleop -- "/demo/cmd_demo" --> box[(장애물 박스<br/>planar move)]
```

### 노드 설명

| 실행 파일 | 노드 | 역할 |
| --- | --- | --- |
| `spawn_prius` | `prius_spawner` | `worlds/model.sdf`의 `__model__`을 차량 이름으로 바꿔 `/spawn_entity` 서비스로 생성. 카메라(640×480, 10 Hz)와 LiDAR(320 샘플, 5 Hz)가 달려 있음 |
| `box_spawn` | `spawn_entity` | `worlds/box.sdf` 박스를 생성 (planar move 플러그인, 네임스페이스 `/demo`) |
| `starter` | `starter` | 인자로 받은 차량 이름(`PR001`/`PR002`)을 `start_car`로 한 번 발행하고 계속 살아 있음 (잘못된 이름이면 종료 코드 1) |
| `controller` | `controller` | 차량 지정 → 5초 대기 → 2초간 2 m/s로 출발 → 이후 `vel_info`로 들어온 속도를 `/{car}/cmd_demo`로 전달. 단계 전환은 타이머로 처리 (실행기를 막지 않음) |
| `line_follower` | `line_follower` | 차선 추종 + 정지선 정지(`driving` → `stopped_at_line` → `leaving_line`) + 장애물 정지/재개. 조향 `angular.z = -delta/300`, 회전이 크면 3 m/s, 아니면 6 m/s |
| `lidar_obstacle_avoidance` | `lidar_obstacle_avoidance` | 스캔마다 가장 가까운 거리를 `distance:<m>`(없으면 `distance:inf`)로 발행. 0.4 m 미만 값이 섞인 스캔은 지면/차체로 보고 무시 |
| `teleop_manager` | `teleop_manager` | 박스를 y = -63 ↔ -77 사이에서 2 m/s로 왕복시킴 (odom으로 도착 판단) |

### 주요 파라미터

| 값 | 위치 | 의미 |
| --- | --- | --- |
| 흰색 HSV `[0,0,200]~[180,30,255]` | `line_tracker.py`, `stopLine_tracker.py` | 차선/정지선 색 범위 |
| 차선 ROI `3h/4-25 ~ 3h/4-5` | `line_tracker.py` | 차선을 찾는 가로 띠 |
| 중앙 보정 `+40` px | `line_tracker.py` | 차선 중앙점 오프셋 |
| 정지선 ROI `h/2+40 ~ h/2+60`, 면적 > 1400 | `stopLine_tracker.py` | 정지선 판정 기준 |
| `stop_duration = 5.0` s | `line_follower.py` | 정지선 정지 시간 |
| `stop_line_clear_frames = 5` | `line_follower.py` | 재출발 후 정지선이 이만큼 연속으로 안 보여야 다시 감지 |
| `obstacle_stop_distance = 6.0` m | `line_follower.py` | 장애물 정지 거리 |
| `obstacle_resume_distance = 7.0` m | `line_follower.py` | 장애물 재출발 거리 (LiDAR 최대 거리 8 m보다 작아야 함) |
| `START_DELAY = 5.0` s, `KICKOFF_DURATION = 2.0` s | `car_controller.py` | 출발 전 대기, 저속 출발 시간 |
| `max_speed = 6`, `max_steer = 0.6458` | `worlds/model.sdf` | 차량 최대 속도/조향각 |

## 디렉터리 구조

```
ros2_term_project/
├── launch/car_sim.launch.py      # 전체 시뮬레이션 런치
├── ros2_term_project/            # 노드 소스 코드
├── worlds/
│   ├── car_track.world           # 실제 사용하는 월드 (트랙, 정지선, 언덕, 보행자)
│   ├── car_track.world.0~2       # 이전 버전 월드 (사용 안 함)
│   ├── model.sdf                 # 카메라·LiDAR를 단 Prius 템플릿
│   ├── box.sdf                   # 움직이는 장애물 박스
│   └── course.material, *.png    # 트랙 바닥 텍스처
├── models/hill/                  # 언덕 모델
└── test/                         # ament 기본 린트 테스트, 수동 스폰 스크립트
```

## 알려진 한계

- 차량 이름이 `PR001`로 고정된 곳이 있습니다 (`lidar_obstacle_avoidance.py`의 `pause_publisher`, 런치 파일).
- 출발 후 2초(저속 출발) 동안은 `line_follower`의 명령을 받지 않으므로 장애물이 있어도 멈추지 않습니다.
- `start_car`를 `ros2 topic echo`로 보려면 `--qos-durability transient_local` 옵션이 필요합니다.
- OpenCV 창이 필요하므로 headless 환경에서는 실행할 수 없습니다.

## 라이선스

런치 파일은 동의대학교 이종민 교수님 코드(Apache License 2.0)를 기반으로 합니다. 패키지 라이선스는 아직 정해지지 않았습니다(`package.xml`의 `TODO`).
