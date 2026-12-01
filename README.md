# HL FMA 2026 자율주행 차량 — 상위 제어 소프트웨어 (ROS2)

자율주행 대회 **HL FMA 2026**(2026.07 ~ 2026.09)에 참가한 소형 전동 차량의 상위 제어기 코드입니다.
카메라, GPS, LiDAR 회피, 주차, 신호등 노드의 명령을 **Arbiter 한 곳에서 골라 CAN으로 하위 제어기(AURIX TC275)에 보내는 구조**입니다.

- 역할: 팀장 / CAN 통신, Arbiter, GPS·경로 추종, 하위 제어기(TC275) 펌웨어 담당
- 환경: Ubuntu, ROS2 Humble, Python, SocketCAN
- 하드웨어: AURIX TC275, u-blox ZED-F9P(RTK GPS), ZED2i 카메라, RPLiDAR, OAK-D

> 하위 제어기 펌웨어(TC275, C)는 별도 개발 환경(AURIX Development Studio)에서 관리해 이 저장소에는 없습니다.
> 이 저장소의 CAN 메시지 정의(`henes_can.dbc`)와 `can_driver.py`가 펌웨어와 맞물리는 부분입니다.

---

## 내가 맡은 부분

| 구분 | 내용 | 위치 |
|---|---|---|
| **CAN 통신** | 상위↔TC275 CAN 500 kbps. 명령, 상태, 진단, 기록용 메시지 6종 정의와 DBC 작성. CANoe, VN1630A로 실차 확인 | `src/waypoint_follower/henes_can.dbc`, `can_driver.py` |
| **Arbiter** | 여러 노드의 명령 중 하나를 우선순위로 골라 **CAN 송신은 Arbiter 한 곳에서만**. 오래된 값 제외, 쓸 값이 없으면 정지. 선택 결과와 이유를 CSV로 기록 | `src/waypoint_follower/waypoint_follower/arbiter_node.py` |
| **GPS / 경로 추종** | RTK 보정 데이터를 시리얼로 직접 넣는 방식으로 GPS 연결. 경로 기록, Stanley 경로 추종, 헤딩 계산 | `src/f9p_bringup`, `src/rtk_bridge`, `waypoint_follower_node.py` |
| **하위 제어기 펌웨어** | 5 ms 타이머 인터럽트 기반 명령 수신·구동·조향·상태 송신, 엔코더 속도 제어, 조향 PI 제어, CAN 끊김 시 구동 차단 | 별도 관리 (이 저장소에 없음) |

**팀원 담당**: 카메라 차선 인식(`zed_camera`), LiDAR 회피(`obstacle_avoidance`), 신호등(`traffic_light`), 주차(`t_parking`, `parallel_parking`, `parking_bridge`) 로직.
**외부 오픈소스**: `zed-ros2-wrapper`, `rplidar_ros`, `ydlidar_ros2_driver`, `handsfree_ros2_imu`.

---

## 시스템 구성

```mermaid
flowchart LR
    GPS["u-blox ZED-F9P<br/>+ rtk_bridge"] --> WF["waypoint_follower<br/>(Stanley 경로 추종)"]
    CAM["ZED2i<br/>zed_camera (차선)"] --> ARB
    WF --> ARB
    LID["LiDAR<br/>obstacle_avoidance"] --> ARB
    TL["OAK-D<br/>traffic_light"] --> ARB
    PK["주차 노드"] --> ARB
    ARB["<b>Arbiter</b><br/>arbiter_node.py<br/>20 Hz, 유일한 CAN 송신자"] -- "CAN 0x200 / 0x203 / 0x204" --> FW["AURIX TC275<br/>하위 제어기 펌웨어"]
    FW -- "CAN 0x101 / 0x102 / 0x104" --> ARB
    FW --> ACT["구동 모터 / 조향 모터"]
    ARB --> LOG["CSV 로그<br/>arbiter_can / arbiter_diag"]
```

### Arbiter 선택 규칙 (20 Hz)

1. 경로 점 번호(idx)로 **이벤트 구간**을 먼저 확인합니다: 정지, GPS 전용, LiDAR 회피, 신호등, 주차.
2. 구간이 아니면 평상시 주행원을 고릅니다: 카메라가 유효하면 카메라, 아니면 GPS.
   - 카메라 유효 조건: 차선 인식 연속 프레임 기준 히스테리시스, 1초 이상 갱신 없으면 제외, GPS 위치가 경로에서 2.5 m 넘게 벗어나면 GPS로 전환
3. 쓸 수 있는 값이 하나도 없으면 **정지(safe_stop)**.
4. 매 틱마다 `category`(누가 운전 중인지), rpm, 조향, enable, 정지 모드를 CSV로 기록합니다.

### CAN 메시지 (`henes_can.dbc`)

| ID | 이름 | 방향 | 내용 |
|---|---|---|---|
| 0x200 | CONTROL | 상위 → TC275 | rpm, 조향, enable, 정지 모드 |
| 0x203 | CONTROL_META | 상위 → TC275 | 목표값, 정지 모드, 송신자 ID, 순번 (기록·진단용) |
| 0x204 | GPS_NAV_STATUS | 상위 → TC275 | 경로 점 번호, 경로 이탈 (기록용) |
| 0x101 | STEERING_STATUS | TC275 → 상위 | 조향 현재각, 목표각, 포텐셔미터 값 |
| 0x102 | DRIVE_STATUS | TC275 → 상위 | 엔코더, rpm, PWM |
| 0x104 | DIAG_STATUS | TC275 → 상위 | **실제 적용된 정지 모드**, 고장 비트, 전압, 순번 에코 |

`DIAG_STATUS`는 "정지 모드를 보냈는데 펌웨어가 정말 적용했는지"를 알 수 없어서 추가한 메시지입니다.
Arbiter가 요청값과 적용값을 비교해 불일치를 로그로 남기고, 실제로 평지 정지 요청이 유지 모드로 적용되는 경우를 로그에서 확인했습니다.

---

## 문제 해결 사례

### 1. 조향 중앙값 오차를 찾아 경로 추종 오차 줄이기

- **상황**: 일직선 경로를 기록하고 Stanley 경로 추종을 시험했는데, 차가 경로와 평행하게 약 0.7 m 옆으로 떠서 달렸습니다.
- **과제**: 상위 경로 추종 알고리즘의 문제인지, 하위 조향 제어의 문제인지 가려야 했습니다.
- **행동**
  - 주행 로그에서 차는 경로와 평행하게 똑바로 가는데 조향 명령은 계속 한쪽으로 일정한 각도(약 -7°)를 보내는 것을 확인하고, 하위의 조향 중앙이 틀어졌다고 판단했습니다.
  - 조향 명령을 0°로 고정하고 직진시켜 차가 한쪽으로 휘는 것을 확인했습니다.
  - 직진 유지에 필요했던 보정 각도를 포텐셔미터 값으로 환산해 펌웨어의 조향 중앙값을 2048에서 1700으로 바꿨습니다.
  - 최대 조향으로 원을 돌아 GPS 궤적으로 회전 반경을 구하고, 실제 최대 조향각이 펌웨어가 가정한 30°가 아니라 14.3°임을 측정해 상위에서 보정했습니다.
- **결과**: 같은 직선 구간의 평균 경로 이탈이 **74 cm → 6.5 cm**로 줄었습니다.

### 2. 카메라 → GPS 전환 순간 조향이 튀는 문제

- **현상**: 주행 중 GPS 전용 구간에 들어가는 순간 조향이 좌우 최대로 한 번씩 크게 꺾였습니다.
- **분석**: 로그에서 전환 순간 조향 명령이 카메라 값에서 Stanley 계산값으로 **계단처럼 바뀌는 것**을 확인했습니다. 경로 이탈은 작은데(수 cm ~ 수십 cm) Stanley 값이 최대치로 튀어 있었고, 원인을 짧은 거리로 구하는 GPS 헤딩의 흔들림으로 봤습니다. 카메라가 운전하는 동안에도 Stanley 값은 계산만 되면서 계속 흔들리고 있었습니다.
- **조치**: GPS 구간 명령에 저역통과 필터를 적용했습니다. 이후 전환 순간을 섞어 주는 블렌딩과, 두 점으로 구하던 헤딩을 최대 0.75 m 구간의 거리 가중평균으로 바꾸는 수정을 넣었습니다.
- **한계**: 블렌딩과 헤딩 수정은 대회 일정 안에 실차 검증을 하지 못했습니다.

---

## 패키지 구조

| 패키지 | 설명 | 담당 |
|---|---|---|
| `waypoint_follower` | 경로 기록·추종(Stanley), **Arbiter**, CAN 드라이버, 주행 로그, 통합 launch | 본인 |
| `f9p_bringup` | u-blox ZED-F9P 실행, GPS→좌표 변환 | 본인 |
| `rtk_bridge` | NTRIP 보정 데이터 → GPS 시리얼 중계 (계정은 `rtk_bridge.py.example` 참고) | 본인 |
| `zed_camera` | ZED2i + YOLOPv2 차선 인식 | 팀원 |
| `obstacle_avoidance` | LiDAR 장애물 회피 상태 머신 | 팀원 |
| `traffic_light` | OAK-D + YOLO 신호등 인식 | 팀원 |
| `t_parking`, `parallel_parking`, `parking_bridge` | T자·평행 주차 | 팀원 |
| `zed-ros2-wrapper`, `rplidar_ros`, `ydlidar_ros2_driver`, `handsfree_ros2_imu` | 센서 드라이버 | 외부 오픈소스 |

## 실행

```bash
cd ~/ros2_ws && colcon build && source install/setup.bash

# GPS + RTK 먼저 (ZED USB3 간섭을 피하려고 따로 띄움)
ros2 launch f9p_bringup f9p_rover.launch.py

# 나머지 전체 (카메라, LiDAR, Arbiter, CAN)
ros2 launch waypoint_follower post_gps_drive.launch.py
```

NTRIP 계정은 `src/rtk_bridge/rtk_bridge.py.example`을 복사해 직접 채워 넣어야 합니다.

## 문서

- [`HANDOFF/`](HANDOFF/) — 구조, 실행 방법, 파라미터, CAN 프로토콜, 알려진 한계 (인수인계용)
- [`docs/dev_log.md`](docs/dev_log.md) — 날짜별 개발 기록 원본 (영문)

## 개발 방식

코드 작성에 AI 도구(Claude)를 활용했습니다. 동작 기준 결정, 실차 시험과 튜닝은 직접 했고, 펌웨어는 골자 설계·수정·리뷰를 맡았습니다.
