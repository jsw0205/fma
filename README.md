# HL FMA 2026 자율주행 차량 — 상위 제어 소프트웨어 (ROS2)

자율주행 대회 **HL FMA 2026**(2026.07 ~ 2026.09) 참가 차량의 상위 제어기 소프트웨어.
카메라, GPS, LiDAR 회피, 주차, 신호등 노드의 명령을 **Arbiter에서 단일 선택하여 CAN으로 하위 제어기(AURIX TC275)에 송신하는 구조**.

| 항목 | 내용 |
|---|---|
| 기간 | 2026.07 ~ 2026.09 |
| 역할 | 팀장 / CAN 통신, Arbiter, GPS·경로 추종, 하위 제어기(TC275) 펌웨어 |
| 개발 환경 | Ubuntu, ROS2 Humble, Python, SocketCAN |
| 하드웨어 | AURIX TC275, u-blox ZED-F9P(RTK GPS), ZED2i, RPLiDAR, OAK-D |

> 하위 제어기 펌웨어(TC275, C)는 AURIX Development Studio 환경에서 별도 관리하여 본 저장소에 미포함.
> 펌웨어와의 인터페이스는 CAN 메시지 정의(`henes_can.dbc`)와 `can_driver.py`.

---

## 담당 범위

| 구분 | 내용 | 위치 |
|---|---|---|
| **CAN 통신** | 상위 제어기–TC275 간 CAN 500 kbps 연결. 명령·상태·진단·기록용 메시지 6종 정의 및 DBC 작성. CANoe, VN1630A로 실차 검증 | `src/waypoint_follower/henes_can.dbc`, `can_driver.py` |
| **Arbiter** | 다중 노드 명령의 우선순위 기반 단일 선택. CAN 송신 지점을 Arbiter로 일원화. 갱신 지연 데이터 배제, 유효 입력 부재 시 정지. 선택 결과 및 사유 CSV 기록 | `src/waypoint_follower/waypoint_follower/arbiter_node.py` |
| **GPS / 경로 추종** | RTK 보정 데이터 시리얼 직접 입력 방식으로 GPS 연동. 경로 기록, Stanley 경로 추종, 헤딩 산출 | `src/f9p_bringup`, `src/rtk_bridge`, `waypoint_follower_node.py` |
| **하위 제어기 펌웨어** | 5 ms 타이머 인터럽트 기반 명령 수신·구동·조향·상태 송신. 엔코더 속도 제어, 조향 PI 제어, CAN 통신 단절 시 구동 차단 | 별도 관리 (본 저장소 미포함) |

- **팀원 개발 모듈**: 카메라 차선 인식(`zed_camera`), LiDAR 회피(`obstacle_avoidance`), 신호등 인식(`traffic_light`), 주차(`t_parking`, `parallel_parking`, `parking_bridge`)
- **외부 오픈소스**: `zed-ros2-wrapper`, `rplidar_ros`, `ydlidar_ros2_driver`, `handsfree_ros2_imu`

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
    ARB["<b>Arbiter</b><br/>arbiter_node.py<br/>20 Hz, 단일 CAN 송신 노드"] -- "CAN 0x200 / 0x203 / 0x204" --> FW["AURIX TC275<br/>하위 제어기 펌웨어"]
    FW -- "CAN 0x101 / 0x102 / 0x104" --> ARB
    FW --> ACT["구동 모터 / 조향 모터"]
    ARB --> LOG["CSV 로그<br/>arbiter_can / arbiter_diag"]
```

### Arbiter 선택 규칙 (20 Hz)

1. 경로 점 번호(idx) 기준 **이벤트 구간** 우선 판정: 정지, GPS 전용, LiDAR 회피, 신호등, 주차
2. 이벤트 구간 외에는 평상시 주행원 선택: 카메라 유효 시 카메라, 그 외 GPS
   - 카메라 유효 조건: 차선 인식 프레임 히스테리시스, 1초 이상 미갱신 시 배제, GPS 기준 경로 이탈 2.5 m 초과 시 GPS로 전환
3. 유효 입력 부재 시 **정지(safe_stop)**
4. 매 주기 `category`(주행 주체), rpm, 조향, enable, 정지 모드 CSV 기록

### CAN 메시지 (`henes_can.dbc`)

| ID | 이름 | 방향 | 내용 |
|---|---|---|---|
| 0x200 | CONTROL | 상위 → TC275 | rpm, 조향, enable, 정지 모드 |
| 0x203 | CONTROL_META | 상위 → TC275 | 목표값, 정지 모드, 송신자 ID, 순번 (기록·진단용) |
| 0x204 | GPS_NAV_STATUS | 상위 → TC275 | 경로 점 번호, 경로 이탈 (기록용) |
| 0x101 | STEERING_STATUS | TC275 → 상위 | 조향 현재각, 목표각, 포텐셔미터 값 |
| 0x102 | DRIVE_STATUS | TC275 → 상위 | 엔코더, rpm, PWM |
| 0x104 | DIAG_STATUS | TC275 → 상위 | **실제 적용 정지 모드**, 고장 비트, 전압, 순번 에코 |

- `DIAG_STATUS`: 송신한 정지 모드의 펌웨어 적용 여부 확인 수단 부재로 추가
- Arbiter에서 요청값과 적용값을 비교하여 불일치 기록. 로그에서 평지 정지 요청이 유지 모드로 적용된 사례 확인

---

## 문제 해결 사례

### 1. 조향 중앙값 오차 보정을 통한 경로 추종 오차 감소

- **상황**: 일직선 경로 기록 후 Stanley 경로 추종 시험 시, 경로와 평행하게 약 0.7 m 벗어난 상태로 주행
- **과제**: 상위 경로 추종 알고리즘과 하위 조향 제어 중 원인 구분
- **행동**
  - 주행 로그 분석: 차량은 경로와 평행하게 직진하나 조향 명령은 일정한 한쪽 각도(약 -7°)를 지속 송신 → 하위 조향 중앙 틀어짐으로 판단
  - 조향 명령 0° 고정 직진 시험으로 차량의 한쪽 쏠림 확인
  - 직진 유지에 필요했던 보정 각도를 포텐셔미터 값으로 환산, 펌웨어 조향 중앙값 2048 → 1700 변경
  - 최대 조향 원주행의 GPS 궤적으로 회전 반경 산출, 실제 최대 조향각 14.3° 측정(펌웨어 가정값 30°) 후 상위에서 보정
- **결과**: 동일 직선 구간 평균 경로 이탈 **74 cm → 6.5 cm**

### 2. 카메라 → GPS 전환 시 조향 명령 급변 문제

- **현상**: GPS 전용 구간 진입 시 조향이 좌우 최대각까지 급변
- **분석**
  - 로그상 전환 시점에 조향 명령이 카메라 값에서 Stanley 계산값으로 불연속 전환되는 것을 확인
  - 경로 이탈은 수 cm ~ 수십 cm 수준이나 Stanley 출력은 최대치 → 짧은 구간으로 산출하는 GPS 헤딩의 변동을 원인으로 판단
  - 카메라 주행 중에도 Stanley 출력이 미사용 상태로 계속 변동하고 있었음
- **조치**: GPS 구간 명령에 저역통과 필터 적용. 이후 전환 구간 블렌딩 및 헤딩 산출 방식 변경(두 점 → 최대 0.75 m 구간 거리 가중평균) 반영
- **한계**: 블렌딩 및 헤딩 산출 변경은 대회 일정 내 실차 검증 미완료

---

## 패키지 구조

| 패키지 | 설명 | 구분 |
|---|---|---|
| `waypoint_follower` | 경로 기록·추종(Stanley), **Arbiter**, CAN 드라이버, 주행 로그, 통합 launch | 직접 개발 |
| `f9p_bringup` | u-blox ZED-F9P 실행, GPS 좌표 변환 | 직접 개발 |
| `rtk_bridge` | NTRIP 보정 데이터 → GPS 시리얼 중계 (계정 설정: `rtk_bridge.py.example`) | 직접 개발 |
| `zed_camera` | ZED2i + YOLOPv2 차선 인식 | 팀원 개발 |
| `obstacle_avoidance` | LiDAR 장애물 회피 상태 머신 | 팀원 개발 |
| `traffic_light` | OAK-D + YOLO 신호등 인식 | 팀원 개발 |
| `t_parking`, `parallel_parking`, `parking_bridge` | T자·평행 주차 | 팀원 개발 |
| `zed-ros2-wrapper`, `rplidar_ros`, `ydlidar_ros2_driver`, `handsfree_ros2_imu` | 센서 드라이버 | 외부 오픈소스 |

## 실행

```bash
cd ~/ros2_ws && colcon build && source install/setup.bash

# GPS + RTK 선기동 (ZED USB3 간섭 회피 목적)
ros2 launch f9p_bringup f9p_rover.launch.py

# 카메라, LiDAR, Arbiter, CAN 통합 기동
ros2 launch waypoint_follower post_gps_drive.launch.py
```

- NTRIP 계정: `src/rtk_bridge/rtk_bridge.py.example` 복사 후 직접 입력

## 문서

- [`HANDOFF/`](HANDOFF/) — 구조, 실행 방법, 파라미터, CAN 프로토콜, 알려진 한계 (인수인계용)
- [`docs/dev_log.md`](docs/dev_log.md) — 날짜별 개발 기록 원본 (영문)

## 개발 방식

- 코드 작성에 AI 도구(Claude) 활용
- 동작 기준 결정, 실차 시험 및 튜닝은 직접 수행
- 펌웨어는 골자 설계, 수정, 리뷰 담당
