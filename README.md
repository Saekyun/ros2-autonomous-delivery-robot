# ROS2 자율주행 배송 로봇 시뮬레이터

LiDAR를 단 배송 로봇이 Gazebo 안에서 위치를 찾고, 배송지를 들러 출발지로 돌아오는 개인 프로젝트입니다. 시뮬레이션에서만 돌렸고 실제 로봇에는 올리지 않았습니다.

## 왜 만들었나

로봇 모델부터 지도 작성, 위치 추정, 경로 주행, 배송 시나리오까지 한 시스템으로 이어 보려고 만들었습니다. 주행 결과는 CSV로 남기고, 실패할 때마다 설정을 하나씩만 바꿔 다시 쟀습니다.

## 방법

```mermaid
flowchart LR
    G[Gazebo<br/>로봇, LiDAR] <--> B[ros_gz_bridge]
    B <--> N[Nav2<br/>AMCL, NavFn, MPPI]
    M[slam_toolbox 지도] --> N
    S[배송 스크립트] --> N
    G --> S
    S --> C[CSV 기록]
```

| 구성 | 내용 |
|---|---|
| 로봇 | 차동 구동, 0.45 × 0.32 m, 2D LiDAR 360도 10Hz, 최대 0.2 m/s |
| 월드 | 4.9 × 4.9 m 방, 고정 상자 2개 |
| 지도 | slam_toolbox, 99 × 99칸, 해상도 0.05 m |
| 위치 추정 | AMCL |
| 주행 | NavFn 경로 계획, MPPI 제어, RotationShim |

## 결과

| 시험 | 성공한 구간 |
|---|---:|
| 출발지와 배송지 왕복 10회 | 20 / 20 |
| 경로 위에 갑자기 놓인 장애물 5회 | 10 / 10 |
| 배송지 3곳 연속 배송 3회 | 11 / 12 |

실패한 1구간은 목표 0.28 m 앞에서 멈춘 경우입니다(허용 범위 0.25 m).

| 연속 배송에서 성공한 11구간의 오차 | 평균 | 최대 |
|---|---:|---:|
| 위치 추정 | 0.066 m | 0.090 m |
| 실제 도착 위치 | 0.188 m | 0.275 m |

최종 설정으로 다시 잰 시험은 연속 배송뿐입니다. 왕복과 장애물 시험은 그 시점의 설정으로 잰 값입니다. 원본 기록은 [results/](src/delivery_robot_simulation/results/)에 있습니다.

`delivery_results_v4.csv`의 앞 12줄이 위 연속 배송 3회입니다. 그 뒤에 더 돌린 6구간은 표에 넣지 않았고, 그중 3구간이 실패했습니다.

### 고친 기록 몇 가지

| 증상 | 원인 | 고친 뒤 |
|---|---|---|
| 성공률이 갑자기 2/11로 떨어짐 | Gazebo가 두 개 떠 있었음 | 실행 전 정리 스크립트 추가, 20/20 |
| 장애물 앞에서 좌우로 망설이다 시간 초과 | 1초마다 경로를 다시 계산 | 막혔을 때만 재계획, 장애물 구간 3/5 → 5/5 |
| 연속 배송 B 구간만 반복 실패 | RViz를 켜면 시뮬레이션이 0.43배속으로 느려짐 | RViz 없이 실행, costmap 초기화, 6/10 → 11/12 |

## 실행 방법

```bash
git clone https://github.com/Saekyun/ros2-autonomous-delivery-robot.git ~/ros2_ws
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash

# 터미널 A
ros2 run delivery_robot_simulation cleanup.sh
ros2 launch delivery_robot_simulation bringup.launch.py

# 터미널 B (1분 뒤, single / obstacle / multi 중 선택)
ros2 run delivery_robot_simulation delivery_mission.py --scenario multi --runs 3 \
  --ros-args -p use_sim_time:=true
```

## 사용 환경

Windows WSL2(Ubuntu 24.04), ROS 2 Jazzy, Gazebo Harmonic

## 한계와 다음에 할 것

- 로봇이 허용 범위 경계에서 멈추는 경향이 있습니다. 목표 근처의 MPPI 설정을 먼저 볼 생각입니다.
- 시험 횟수가 적습니다. 최종 설정으로 세 시험을 각각 10회 이상 다시 재야 합니다.
- 움직이는 장애물은 시험하지 않았습니다.
- 지도의 12%가 미확인 영역입니다. LiDAR가 약 0.52 m 높이에 있어 그보다 낮은 물체는 보지 못합니다.
