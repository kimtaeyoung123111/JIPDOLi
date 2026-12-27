# AMR Nav2 — Yahboom 4WD 실차 자율주행

Yahboom 4WD 섀시에 Jetson Nano, RPLIDAR C1, UM7 IMU를 올려 만든 실내 자율주행 로봇(AMR).
ROS 2 Jazzy 기반으로, 젯슨은 센서와 모터를 담당하고 노트북에서 Nav2로 경로 계획과 주행 제어를 한다.

<!-- TODO: 주행 GIF, 차량 사진, RViz 화면 캡처 넣기 (예: docs/demo.gif) -->

## 하드웨어

| 구성 | 부품 | 연결 |
|---|---|---|
| 섀시 | Yahboom 4WD 엔코더 모터 섀시 (스키드 조향) | |
| 모터 드라이버 | Yahboom 4채널 엔코더 모터 드라이버 보드 | USB 시리얼 → `/dev/yahboom_motor` (udev) |
| 메인 보드 | Jetson Nano 4GB | JetPack + Docker (`ros:jazzy-ros-base`) |
| 라이다 | RPLIDAR C1 | USB (CP2102N, `/dev/serial/by-id/...`) |
| IMU | Redshift Labs UM7 | 40핀 UART (`/dev/ttyTHS1`) |
| 원격 PC | 노트북, Ubuntu 24.04 + ROS 2 Jazzy | 젯슨과 같은 Wi-Fi |

## JIPDOLI 사진

<p align="center">
  <img width="47%" alt="JIPDOLI 위" src="https://github.com/user-attachments/assets/46d86fc7-7a4b-4328-93fb-2e553ade49b4">
  <img width="48.7%" alt="JIPDOLI 측면" src="https://github.com/user-attachments/assets/bfa3de40-8e74-41a1-a02c-c1f7defc2412">
</p>

## 시스템 구성

Jetson Nano에서 Nav2를 함께 돌리면 주행 중 CPU 100%로 Nav2가 멈췄다.
그래서 젯슨은 센서·모터·오도메트리만 맡고, Nav2와 RViz는 노트북에서 실행한다.

```mermaid
flowchart LR
  subgraph JETSON["Jetson Nano (Docker)"]
    BR["cmd_vel_bridge"]
    IMU["imu_publisher"]
    EKF["ekf_filter_node<br/>(robot_localization)"]
    LID["sllidar_node"]
    RSP["robot_state_publisher"]
  end
  subgraph LAPTOP["노트북"]
    NAV["Nav2<br/>AMCL · NavFn · RPP"]
    RV["RViz2"]
  end
  MOTOR[("모터 드라이버")] <-->|USB 시리얼| BR
  UM7[("UM7")] -->|UART| IMU
  C1[("RPLIDAR C1")] -->|USB| LID
  BR -->|/wheel/odom| EKF
  IMU -->|/imu/data| EKF
  EKF -->|"/odom, TF odom→base_link"| NAV
  LID -->|/scan| NAV
  RSP -->|"TF, /robot_description"| RV
  NAV -->|/cmd_vel| BR
```

| 노드 | 하는 일 |
|---|---|
| `cmd_vel_bridge` | `/cmd_vel`을 좌우 바퀴 속도로 바꿔 모터 보드에 시리얼로 전송. 엔코더로 잰 실제 속도를 `/wheel/odom`으로 발행 |
| `imu_publisher` | UM7 자이로 각속도를 적분해 방향(yaw)과 회전 속도를 `/imu/data`로 발행 |
| `ekf_filter_node` | 바퀴 전진 속도 + IMU 방향을 합쳐 `/odom`과 TF `odom → base_link` 발행 |
| `sllidar_node` | 라이다 `/scan` 발행 ([Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) 원본 사용) |
| `robot_state_publisher` | URDF로 센서 위치 TF와 RViz용 3D 모델 발행 |
| Nav2 | AMCL 위치 추정, NavFn 경로 계획, Regulated Pure Pursuit 경로 추종 |

## 폴더 구조

```
amr-nav2/
├── amr_description/        # URDF, 메시(STL), RViz 설정 (젯슨·노트북 공용)
├── jetson/
│   ├── amr_bringup/        # 모터 브리지, IMU 노드, EKF·SLAM 설정, robot.launch.py
│   ├── docker/             # 컨테이너 생성 스크립트
│   └── udev/               # 모터 보드 고정 장치 이름 규칙
└── laptop/
    └── amr_nav/            # Nav2 설정, 지도(room2), 주행 녹화 분석 스크립트
```

## 설치

### 젯슨 (Jetson Nano)

```bash
# 1) 모터 보드 udev 규칙 (젯슨 본체에서)
sudo cp jetson/udev/99-yahboom-motor.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

# 2) 워크스페이스에 코드 받기 (젯슨 본체의 ~/ros2_ws 가 컨테이너에 공유됨)
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone <https://github.com/kimtaeyoung123111/JIPDOLi>
git clone https://github.com/Slamtec/sllidar_ros2.git

# 3) 컨테이너 생성 후 진입
bash ~/ros2_ws/src/amr-nav2/jetson/docker/run_container.sh
```

컨테이너 안에서:

```bash
apt update && apt install -y python3-pip python3-serial \
  ros-jazzy-robot-localization ros-jazzy-slam-toolbox \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro
pip3 install um7py==0.5.18 --break-system-packages

cd /root/ros2_ws
colcon build --packages-select sllidar_ros2 amr_description amr_bringup
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc
```

### 노트북

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src && git clone <(https://github.com/kimtaeyoung123111/JIPDOLi)>
cd ~/ros2_ws && colcon build --packages-select amr_description
source ~/ros2_ws/install/setup.bash
```

`ROS_DOMAIN_ID`, RMW는 기본값을 그대로 쓴다. 노트북과 젯슨이 같은 Wi-Fi에 있으면 된다.

## 실행

```bash
# [젯슨 컨테이너] 배터리 스위치를 켜고 5초 뒤 실행 (모터 보드 부팅 대기)
# 실행 후 5초 동안 차를 건드리지 않는다 (IMU 영점 측정)
ros2 launch amr_bringup robot.launch.py

# [노트북] Nav2
AMR=~/ros2_ws/src/amr-nav2/laptop/amr_nav
ros2 launch nav2_bringup bringup_launch.py \
  map:=$AMR/room2.yaml params_file:=$AMR/nav2_params_v2_full_fast.yaml \
  use_sim_time:=False log_level:=warn

# [노트북] RViz (차량 모델이 보이는 설정)
rviz2 -d $(ros2 pkg prefix amr_description)/share/amr_description/rviz/nav2_with_model.rviz
```

RViz에서 `2D Pose Estimate`로 시작 위치를 찍은 뒤 `2D Goal Pose`로 목표를 보낸다.

### 지도 만들기

```bash
# [젯슨] SLAM 포함 실행
ros2 launch amr_bringup robot.launch.py slam:=true
# [노트북] 키보드로 집 안을 돌며 지도를 만든 뒤 저장
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/room3
```

## 주요 설정값

| 항목 | 값 |
|---|---|
| 최대 속도 (브리지 안전 상한) | 0.3 m/s |
| 명령 끊김 시 자동 정지 (워치독) | 0.5 s |
| 경로 추종 속도 (RPP `desired_linear_vel`) | 0.16 m/s |
| 로봇 반경 / 팽창 반경 | 0.15 m / 0.25 m |
| 목표 도착 허용 오차 | 0.1 m, 0.1 rad |
| AMCL 파티클 | 500 ~ 2000 |

## 문제 해결 기록

<!-- TODO: 아래 내용을 본인 말로 다시 쓰기. 무엇을 보고 원인을 찾았는지 한 줄씩 덧붙이면 좋음 -->

**명령보다 2.5배 느리게 주행**
엔코더로 실측해 모터 보드 속도 명령(`$spd`)의 단위가 mm/s임을 확인했다. m/s → mm/s 변환 배율을 400에서 1000으로 바로잡았다.

**주행 거리 오차**
2 m 주행 시 약 4 cm가 모자랐다. 바퀴 지름 설정을 67.00 mm에서 65.66 mm로 보정했다.

**IMU 회전각이 실제보다 작게 나옴**
손으로 360도 돌렸는데 방향은 약 63도만 증가했다. `um7py` 0.5.18이 각속도를 각도용 배율로 나누는 문제였고, 노드에서 배율(91.02222 / 16)을 보정했다.

**IMU 적분 오차**
패킷이 약 0.3초마다 몰려 도착해 도착 시각으로 적분하면 값이 빠졌다. 센서가 기록한 시각(`time_stamp`)으로 적분하도록 바꿨다. 정지 구간에서는 자이로 바이어스를 다시 추정한다(ZUPT).

**지자기 센서 미사용**
모터 자기장 간섭 때문에 지자기를 쓰지 않고 자이로 적분만으로 방향을 만든다.

**스키드 조향 회전 미끄러짐**
바퀴 엔코더로 계산한 회전 속도가 부정확해 EKF에서는 바퀴의 전진 속도만 쓰고 회전은 IMU를 쓴다. 회전 명령이 실제와 맞도록 제자리 회전 보정 스크립트(`ros2 run amr_bringup wheelbase_calib`)로 유효 바퀴 간격(`WHEEL_BASE`)을 보정한다.

**엔코더 값이 순간적으로 튐**
녹화에서 1.8 m/s가 확인됐고, EKF가 순간이동으로 계산하고 안전장치가 불필요하게 긴급 정지했다. 한 번 튄 값은 버리고, 3회 연속이면 실제 이상으로 보고 안전장치로 넘긴다.

**모터 보드 설정 유실**
보드가 부팅 중일 때 설정을 보내면 놓쳐서, 같은 명령에 가끔 훨씬 빠르게 반응했다. 연결 후 대기, 설정 2회 전송, 3초마다 재전송을 넣었다. 엔코더 속도와 명령을 비교해 이상하면 긴급 정지 후 설정을 다시 보낸다.

**USB 포트 번호가 바뀜**
모터 보드는 udev 규칙으로 `/dev/yahboom_motor`, 라이다는 `/dev/serial/by-id/` 경로로 고정했다.

## 한계와 다음 단계

- 직진 시 한쪽으로 약간 쏠린다. Nav2 경로 추종에는 영향이 작아 그대로 두었다.
- 다음 단계: SO-ARM101 로봇팔 탑재.

## 참고

<!-- TODO: 실제 사용 방식에 맞게 고쳐 쓰기 -->
코드 작성에 AI(Claude)의 도움을 받았으며, 하드웨어 구성·실측 보정·디버깅·파라미터 튜닝은 직접 수행했다.
