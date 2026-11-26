# ROS2 자율주행 로버 - 프로젝트 오버뷰

## 한 문장 요약
**GPS/RTK + 다중 센서 융합 기반의 완전 자율주행 지상 로봇으로, 실제 운영 환경에서 정밀 위치 추적, 차선 인식, 신호등 감지, 자동 회피를 통합하는 시스템**

## 시스템 아키텍처

```
┌─────────────────────────────────────────────────────────────┐
│                    CONTROL ARBITER                          │
│            (우선순위 기반 다중 입력 중재)                    │
└────┬────────────────────┬──────────────────────┬────────────┘
     │                    │                      │
     ▼                    ▼                      ▼
  GPS         CAMERA           OBSTACLE         TRAFFIC
 CONTROL    LANE TRACKING      AVOIDANCE         LIGHT
  NODE      (YOLOPv2)         (LiDAR)        (OAK-D YOLO)
     │           │                │              │
     └───────────┴────────────────┴──────────────┘
              │
              ▼
        ┌──────────────┐
        │  CAN DRIVER  │
        │  (Motor Ctrl)│
        └──────────────┘
```

## 핵심 데이터 흐름

```
센서 입력                               제어 출력
─────────────────────────────────────────────────

GPS/RTK ──┐
IMU ──────┼──► Waypoint Follower ──┐
Mag ──────┤    (Stanley Controller) ├──► Control Arbiter ──► CAN
          │                         │
Camera ───┼──► Lane Tracker ────────┤     (RPM, Steering
(YOLOPv2) │    (YOLO Inference)    │      Enable, Stop)
          │                         │
LiDAR ────┼──► Obstacle Avoidance ─┤
          │    (State Machine)     │
          │                         │
Traffic ──┴──► Signal Detector ────┘
Light          (OAK-D YOLO)
```

## 패키지별 상세 설명

### 1. **f9p_bringup** - GPS/RTK bring-up 시스템
**책임**: u-blox ZED-F9P 센서 초기화, NTRIP RTCM 수신, 위치 발행
- ✅ **문제 해결**:
  - ROS ublox_gps 드라이버에 RTCM ROS 구독자 부재 → `rtk_bridge.py` 개발로 직렬 인터페이스 우회
  - USB 연결 불안정성 → `/dev/serial/by-id` 심볼릭 링크 도입
  - EEPROM 설정 미저장 → rate 설정에 `save:` 블록 추가
- **성과**: Float/Fixed RTK 안정적 확보

### 2. **rtk_bridge** - NTRIP ↔ Serial 릴레이
**책임**: 인터넷의 NTRIP 마운트 포인트에서 RTCM을 다운로드하여 GPS 수신기 직렬 포트로 전송
- 순수 Python 스크립트 (ROS 노드 아님)
- 초기 GGA 읽기 실패 처리 → 기본값으로 폴백

### 3. **waypoint_follower** - 메인 자율주행 엔진
**책임**: GPS 위치 추적, 제어 계산, 멀티센서 제어 발행

#### 하위 노드:
- **waypoint_follower_node.py** - 메인 제어 루프
  - Stanley 컨트롤러 구현
  - GPS 속도 버그 수정 (wall-clock vs GPS timestamp)
  - 거리 기반 헤딩 계산 (`heading_lookback_m`)
  - 곡률 기반 RPM 자동 감속
  
- **arbiter_node.py** - 다중 소스 중재기
  - 우선순위: GPS 이벤트 존 > 카메라 > GPS 추적 > 안전 정지
  - GPS 횡방향 오류 기반 카메라 출력 검증
  - 카메라 프레임 카운트 이중화 (10 나쁜 프레임 탈출, 3 좋은 프레임 진입)
  - 신호등 처리: 접근 시 감속, 정지선 시 정지 또는 진행
  
- **can_driver.py** - CAN 버스 인터페이스
  - 스티어링 스케일 변환: 펌웨어 30° → 실제 14.3° (`CAN_STEER_SCALE ≈ 2.098`)
  - CAN 프레임 조합: RPM, steering angle, enable, stop mode
  
- **stanley_controller.py** - 제어 알고리즘
  - 횡방향 오류 항: 경로에서 벗어난 거리 제어
  - 헤딩 오류 항: 목표 방향 추적
  - 물리적 가능성 검증: 코너 곡률 > 회전 반경 → 풀 스티어링 락
  - 예상 조향: 코너 진입 전 선회 시작
  - **S-커브 버그 수정**: 방향 반전 시 누적 각도 재설정

#### 지원 노드:
- **mag_calibrate.py** - 자기계 하드 아이언 캘리브레이션
- **imu_drift_test.py** - 자이로 적분 드리프트 벤치 테스트
- **mpl_viz_node.py** - 실시간 경로/목표 시각화 (matplotlib)
- **gps_quality_live_plot.py** - GPS 품질 모니터링 (ZED 간섭 테스트용)

### 4. **handsfree_ros2_imu** - IMU 드라이버
**책임**: HandsFree HFI-A9로부터 자이로스코프, 자기계 데이터 수신
- **의존성 문제 해결**:
  - `python3-transforms3d` NumPy 2.x 비호환성 → pip 업그레이드
  - `ros-humble-tf-transformations` 설치 필요
- **헤딩 융합 기능**:
  - 자이로 통합: GPS 수정 간 빠른 보간 (벤치: ±0.3° 정적 오차)
  - 자기계: 정지 상태 절대 헤딩 (자기 편각 보정: -8.0° for SK)

### 5. **zed_camera** - 카메라 + 차선 추적
**책임**: ZED2i 카메라에서 frames 수신, YOLOPv2로 차선 인식, 조향 각도 발행
- **주요 문제 해결**:
  - `setup.cfg` 누락 → console_scripts 경로 문제로 `ros2 run` 실패 → 2줄 수정으로 해결
  - GPU 학습 기대 안함 (`device:=cuda` 문자열 오류) → 기본값 `"0"` 사용
  - NumPy<2 requirement: `cv_bridge` 호환성
  
- **노드 선택**:
  - **yolopv2_zed_rpm_node** (현재): EMA 기반 차선폭 학습, 왼쪽/오른쪽 현수막, 좋은 성능
  - yolopv2_zed_node (deprecated): 슬라이딩 윈도우 방식
  
- **기능**:
  - 단일 차선 가시성 처리 (EMA 학습으로 부재 차선 예측)
  - 곡률 기반 자동 감속
  - FPS 캡 (기본 50fps, 불필요한 추론 방지)

### 6. **traffic_light** - 신호등 감지
**책임**: OAK-D 카메라에서 신호등 상태 감지 (빨강/초록)
- **아키텍처**:
  - 버전 관리: depthai<3 (v2 API 사용)
  - 30프레임 디바운싱: 빨간불 가능성 25/30 이상 판단
  - 백그라운드 추론 스레드로 ROS spin 차단 방지
  
- **안전성**:
  - 하드웨어/의존성 부재 시 우아하게 비활성화 (crash 없음)
  - control_arbiter에서 타임아웃으로 안전하게 실패 (빨강 가정)

- **의존성 해결**:
  ```bash
  pip3 install "depthai<3" ultralytics
  pip3 uninstall -y opencv-python  # ultralytics 번들 충돌 해결
  pip3 install "numpy<2"           # cv_bridge 호환성
  ```

### 7. **obstacle_avoidance** - LiDAR 자동 회피
**책임**: RPLiDAR A3M1에서 장애물 감지, HENES 로버 회피 전략 실행
- **상태 머신**: CLEAR → AVOID → PASS → RETURN → CLEAR
- **arbiter 통합**:
  - `write_can_directly=false`: arbiter에 의해 중재됨
  - 원시 펌웨어 스케일 스티어링(-30/30) 사용 (CAN_STEER_SCALE 미적용)
  
- **알려진 이슈** (미적용):
  - turn_radius_override: 이론값 1.27m → 측정값 2.87m 사용 필요
  - avoid_rpm(30) > cruise_rpm(15): 역순서 (안전상 느린 회피 권장)

### 8. **zed-ros2-wrapper** - Stereolabs 공식 드라이버
**책임**: ZED2i 카메라 초기화, 스테레오 이미지 발행
- Stereolabs GitHub에서 소스 클론, 빌드

---

## 주요 기술적 성과

### 1️⃣ 하드웨어 캘리브레이션의 정밀성
```
문제: 펌웨어 30° 커맨드 → 실제 14.3° 회전
원인: POT_CENTER 오정렬 + STEER_MAX_ANGLE 오설정

진단:
- 드라이브 로그 분석 (Kasa 원형 맞춤)
- 반경 2.874m 측정 → atan(0.735/2.874) = 14.35°
  
해결:
- CAN_STEER_SCALE 계수 적용 (2.098×)
- 모든 제어 코드에서 send_control_true_deg() 사용 강제

결과: 스티어링 정확도 대폭 개선, 코너 완주 성공
```

### 2️⃣ 다중 센서 중재 아키텍처
- **단일 쓰기자 원칙**: arbiter만 CAN에 쓰기 (다중 쓰기 동시성 버그 방지)
- **우선순위 체인**: 이벤트 존 > 카메라 > GPS > 안전 정지
- **입력 검증**: 카메라 출력에 GPS 횡방향 오류 검증 추가 (잘못된 차선 감지 회피)
- **안전한 디그레이드**: 타임아웃/실패 시 다음 우선순위로 자동 폴백

### 3️⃣ 실시간 EMI 문제 해결
```
증상: GPS Float 고정, Fixed 진행 불가
원인: ZED2i USB3 1-6GHz → GPS L1 간섭
진단: 물리적 케이블 분리 후 해결 확인
결과: 실제 차량 배선 설계에 반영
```

---

## 개발 상태 체크리스트

### ✅ 완료 (Production)
- [x] GPS/RTK 안정화 및 Float/Fixed 확보
- [x] 직선 주행 (횡방향 오류 0.105m RMSE)
- [x] 코너 주행 (풀 코스 완주)
- [x] IMU 헤딩 융합 (자이로/자기계)
- [x] Stanley 컨트롤러 최적화
- [x] CAN 스티어링 캘리브레이션
- [x] Control Arbiter (다중 소스 중재)
- [x] ZED2i 카메라 통합
- [x] YOLOPv2 차선 추적
- [x] LiDAR 자동 회피 통합

### 🟡 부분 완료 (Live Testing)
- [x] OAK-D 신호등 감지 (코드 통합, 하드웨어 미테스트)
  - [ ] 실제 OAK-D 연결 후 필드 테스트 필요
  - [ ] 신호등 탐지 정확도 검증

### 🔴 미적용 (Known Issues)
- [ ] `obstacle_avoidance`의 turn_radius_override (이론 1.27m → 측정 2.87m)
- [ ] `obstacle_avoidance`의 avoid_rpm (현재 30, 안전상 15 권장)
- [ ] 스티어링 거칠기 (POT_TOLERANCE/MIN_PWM_PERCENT)
- [ ] 속도 기반 lead distance 보정 (현재 속도 무관)
- [ ] 소프트아이언 자기계 캘리브레이션 (현재 하드아이언만)
- [ ] 글로벌 가장 가까운 웨이포인트 검색 최적화 (자기 교차로 버그)

### 🔄 진행 중 (Current Development)
- GPS 초기 수정 습득 시간 개선 (VRS vs RTK-RTCM32 선택)
- 스티어링 중앙값 2차 로버 캘리브레이션 대기
- 신호등 감지기 필드 테스트

---

## 실행 명령어 요약

### 기본 스택
```bash
# GPS/RTK (필수)
ros2 launch f9p_bringup f9p_rover.launch.py

# 또는 스택 전체 (카메라 포함)
ros2 launch waypoint_follower integrated_drive.launch.py

# GPS 먼저 안정화한 후 나머지
ros2 launch f9p_bringup f9p_rover.launch.py
# [Float/Fixed 확인 후]
ros2 launch waypoint_follower post_gps_drive.launch.py
```

### 개발/디버깅
```bash
# 상태 스냅샷
./src/waypoint_follower/scripts/status_check.sh

# 자기계 캘리브레이션 (360° 회전)
ros2 run waypoint_follower mag_calibrate

# 자이로 드리프트 벤치 테스트
ros2 run waypoint_follower imu_drift_test

# GPS 품질 모니터링 (ZED 간섭 테스트)
ros2 run waypoint_follower gps_quality_live_plot

# 웨이포인트 기록
ros2 run waypoint_follower waypoint_recorder_node --ros-args \
  -p output_file:=/home/a/ros2_ws/src/waypoint_follower/waypoints/new_path.csv
```

---

## 팀원 인수인계 가이드

**주의사항**:
1. ✋ **ZED + GPS 동시 부팅 금지**: USB3 EMI → GPS Fixed 진행 안 됨
   - GPS를 먼저 시작하고 Float/Fixed 확인 후 ZED 시작
   - 또는 `post_gps_drive.launch.py` 사용

2. 🔧 **CAN 스티어링 스케일**: `send_control_true_deg()` 필수
   - 새 제어 코드 추가 시 절대 `send_control()` 직접 호출 금지

3. 🧲 **IMU/자기계 재위치시**: mag_calibrate.py로 재캘리브레이션
   - 하드 아이언 offset 설정 필수

4. 📊 **첫 필드 테스트**: GPS Float → Fixed 진행 시간 기록
   - 날씨, 위치, 장비 상태 메모해두기

---

**최종 업데이트**: 2026-11-26  
**프로젝트 진행 기간**: 2026-07-23 ~ 현재 (약 4개월)  
**주요 성과**: 실제 환경에서 안정적인 다중 센서 자율주행 시스템 운영

## 환경 정보
- **개발 환경**: Python 3.10.12, ROS2 Humble, PyTorch 2.13.0+cu130
- **코드 규모**: 129개 Python 파일, 39개 C++ 파일, 358개 헤더 파일
- **패키지 수**: 11개 ROS2 패키지
- **총 커밋**: 50+ 커밋 (기능별 단위 커밋)
