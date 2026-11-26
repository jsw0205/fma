# ROS2 자율주행 로버 프로젝트 - 이력서 요약

## 프로젝트 개요
GPS/RTK 기반 정밀 위치추적과 다중 센서 융합을 이용한 완전 자율주행 지상 로봇(로버) 시스템 개발. 실제 운영 환경에서 검증된 하드웨어-소프트웨어 통합 프로젝트.

## 기술 스택
- **프레임워크**: ROS2 (Humble)
- **언어**: Python 3, C++
- **센서**: u-blox ZED-F9P (GPS/RTK), HandsFree HFI-A9 (IMU), ZED2i (카메라), RPLiDAR A3M1 (LiDAR), OAK-D (신호등 감지)
- **컴퓨터 비전**: YOLOPv2 (차선 인식), YOLO v8 (신호등 감지)
- **제어**: CAN 버스, NTRIP 기반 RTK 시스템
- **개발 환경**: NVIDIA CUDA, PyTorch

## 주요 기여 및 기술 성과

### 1. GPS/RTK 통합 및 최적화
- **문제 해결**: ROS ublox_gps 드라이버에 RTCM 구독자 부재 발견 및 해결 (rtk_bridge.py 개발)
- **USB 연결 안정화**: 재부팅 후에도 안정적인 장치 검색을 위해 `/dev/serial/by-id` 심볼릭 링크 도입
- **성과**: 안정적인 GPS Float/Fixed RTK 확보, 실시간 위치 정확도 3cm 이내 달성

### 2. 스티어링 보정 및 제어 최적화
- **하드웨어 캘리브레이션**: 펌웨어 기울기 최대값(30°)과 실제 기울기(14.3°) 불일치 발견 및 검증
  - GPS 드라이브 로그 분석으로 원형 주행 반경 계산 (Kasa 대수적 맞춤법)
  - 비선형 변환 계수(CAN_STEER_SCALE ≈ 2.098) 도입으로 정확한 스티어링 제어 구현
- **Stanley 컨트롤러 개선**:
  - 거리 기반 전방 보기 (`curve_lookahead_m`) 구현으로 코너의 곡률을 정확하게 포착
  - 물리적 실현 불가능한 코너를 감지하여 풀 스티어링 록 전략 자동 적용
  - 예상 조향 혼합으로 고속 코너 진입 시 외측 주행 제거
  - S-커브 버그 수정 (방향 반전 시 각도 합산 재설정)

### 3. IMU/자기계 기반 헤딩 융합
- HandsFree HFI-A9 IMU 드라이버 통합 (GitHub 클론 + 의존성 수정)
- **기능**:
  - 자이로스코프: GPS 수정 간 빠른 헤딩 업데이트 (~±0.3° 정적 오차)
  - 자기계: 자기 편각 보정 및 경질 철심 캘리브레이션으로 정지 상태 절대 헤딩 제공
- 헤딩 기반 거리 방식 (`heading_lookback_m`) 도입으로 GPS 신호 손실 시 견고한 추적

### 4. 다중 센서 제어 통합 (Control Arbiter)
- **아키텍처**: 여러 제어 소스(카메라, GPS, LiDAR 회피)가 하나의 CAN 버스에 안전하게 접근하도록 우선순위 기반 중재
  - GPS 이벤트 존 (`stop`, `gps_priority`, `avoid`, `traffic_light` 타입)
  - 카메라 차선 추적 (프레임 카운트 이중화, 300ms 타임아웃)
  - GPS 횡방향 오류 기반 카메라 출력 검증
  - LiDAR 자동 회피 (CLEAR → AVOID → PASS → RETURN 상태 머신)

### 5. 카메라 및 신호등 시스템 통합
- **ZED2i 통합**: ZED SDK 설치, CUDA 13.0 호환성 해결, PyTorch 2.13 GPU 추론
- **YOLOPv2 차선 추적**: 
  - 단일 차선 가시성 처리 (EMA 기반 차선폭 학습)
  - 좌/우 현수막으로 신뢰도 개선
  - 곡률 기반 자동 감속 (코너 앞에서 RPM 조정)
- **신호등 감지** (OAK-D + YOLO v8):
  - 30프레임 버퍼 기반 디바운싱 (빨간불 가능성 25/30 이상)
  - idx 기반 거리 인식 동작 (접근 시 감속, 정지선 시 정지/진행)
  
### 6. USB3 EMI 해결 및 문제 해결
- **GPS vs ZED 간섭**: Float 고정이 되지 않는 문제 발견 및 케이블 분리로 해결
  - 원인: ZED2i USB3 1-6GHz 전자기 간섭이 GPS L1(1575.42MHz) SNR 저하
  - 해결: 실제 차량 배선에서 두 케이블을 물리적으로 분리
- **라이브 테스트 중 버그 발견 및 수정**:
  - `mpl_viz` Null Island(0,0) 표시 버그: 고정된 위치가 아닌 실제 수정이 있을 때만 원점 설정
  - 카메라 모드 탈출 실패: 스티어 값이 아닌 `lane_valid` 토픽 직접 모니터링

### 7. 시스템 통합 및 배포
- **통합 런치 파일** (`integrated_drive.launch.py`):
  - GPS → 카메라 → arbiter 최적 시작 순서 (USB 컨텐션 회피)
  - 포스트-GPS 런치 (GPS 안정화 후 카메라 시작)
- **매개변수 타입 안정성**: LaunchConfiguration을 ParameterValue로 래핑하여 ROS 매개변수 타입 불일치 해결
- **상태 모니터링 스크립트** (`status_check.sh`): 5+ 터미널이 필요했던 시스템 상태 진단을 단일 명령어로 통합

## 주요 성과 지표
- ✅ GPS Float/Fixed RTK 안정적으로 확보 (실외 맑은 날씨 기준 초단위)
- ✅ 직선 주행 횡방향 오류 0.105m RMSE 달성 (보정 전 1.07m)
- ✅ 코너 주행 완주 성공 (보정 전 막힘 발생)
- ✅ 실시간 다중 센서 융합으로 안정적인 자율주행 운영
- ✅ 모든 소프트웨어 스택이 하드웨어 이상 상황에서 우아하게 성능 저하 (crash 없음)

## 문제 해결 능력
- 하드웨어/소프트웨어 경계의 복잡한 문제 진단 및 해결
- 드라이브 로그 분석을 통한 제어 파라미터 최적화
- 실시간 시스템에서의 동시성 문제 (USB 충돌) 발견 및 설계 수정
- 전자기 간섭(EMI) 물리적 문제 원인 규명 및 해결

## 프로젝트 구조
```
ros2_ws/
├── src/
│   ├── f9p_bringup/          # GPS/RTK bring-up
│   ├── rtk_bridge/            # NTRIP → serial RTCM 릴레이
│   ├── waypoint_follower/     # 메인 제어 노드, Stanley 컨트롤러, arbiter
│   ├── handsfree_ros2_imu/    # IMU 드라이버
│   ├── zed_camera/            # ZED2i + YOLOPv2
│   ├── traffic_light/         # OAK-D + YOLO 신호등
│   ├── obstacle_avoidance/    # LiDAR 회피
│   ├── zed-ros2-wrapper/      # Stereolabs 공식 ZED 드라이버
│   └── [기타 하드웨어 드라이버]
└── scripts/                   # 진단 및 유틸리티 스크립트
```

---
**작성일**: 2026-11-05  
**최종 업데이트**: 2026-11-26  
**상태**: 🟢 Production-Ready (신호등 하드웨어 테스트 제외)  
**최근 커밋**: `599dd53` (포트폴리오: 프로젝트 정리 및 이력서 문서 추가)

## 프로젝트 통계
- **코드**: 129개 Python 파일, 39개 C++ 파일, 358개 헤더 파일
- **패키지**: 11개 ROS2 패키지 (f9p_bringup, waypoint_follower, zed_camera 등)
- **개발 기간**: 2026-07-23 ~ 현재 (약 4개월)
- **총 커밋**: 50+ (주요 기능별 단위 커밋)

## 개발 환경
- **ROS2**: Humble
- **Python**: 3.10.12
- **PyTorch**: 2.13.0+cu130 (GPU 추론 지원)
- **ZED SDK**: 5.4.1
- **CUDA**: 13.0+
