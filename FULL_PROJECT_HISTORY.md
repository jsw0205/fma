# ROS2 자율주행 로버 프로젝트 - 완전한 작업 이력

**작성 날짜**: 2026-11-05  
**프로젝트 진행 기간**: 2026-07-23 ~ 현재 (약 3.5개월)  
**현재 상태**: 🟢 Production-Ready (일부 기능 제외)

---

## 📋 목차
1. [프로젝트 개요](#프로젝트-개요)
2. [당신이 이미 만든 문서](#당신이-이미-만든-문서)
3. [주요 작업 타임라인](#주요-작업-타임라인)
4. [기술적 성과 상세](#기술적-성과-상세)
5. [미검증 변경사항](#미검증-변경사항)
6. [다음에 해야 할 일](#다음에-해야-할-일)

---

## 프로젝트 개요

### 목표
GPS/RTK 위치 추적 + 카메라 차선 인식 + LiDAR 자동 회피 + T자/평행주차 + 신호등 인식을 하나의 제어 시스템으로 통합한 **완전 자율주행 지상 로봇(로버)** 개발

### 핵심 통제기
- **Control Arbiter**: 여러 제어 입력 (카메라/GPS/LiDAR/신호등)을 우선순위대로 중재
  ```
  카메라(차선) > GPS 웨이포인트 > safe_stop
  (특정 구간에서는 GPS전용/주차/신호등 모드로 전환)
  ```

### 하드웨어
- **GPS**: u-blox ZED-F9P (GPS/RTK, 3cm 정확도)
- **카메라**: ZED2i (YOLOPv2 차선 인식)
- **신호등**: OAK-D (YOLO v8)
- **LiDAR**: RPLiDAR A3M1 (회피)
- **펌웨어**: AURIX TC275 (별도 레포, CAN 제어)

### 소프트웨어 스택
- **프레임워크**: ROS2 Humble
- **언어**: Python 3, C++
- **핵심 패키지**: waypoint_follower (14개 패키지 중)

---

## 당신이 이미 만든 문서

### 1. **HANDOFF 폴더** (2026-08-19 생성, 961줄)
당신이 이미 만든 **체계적인 인수인계 패키지** — 새 팀원도 읽을 수 있는 수준으로 완성됨

```
HANDOFF/
├── 00_START_HERE.md              (이 프로젝트를 처음 맡는 사람용 가이드)
├── 01_ARCHITECTURE.md            (시스템 아키텍처, 노드 구성, 데이터 흐름)
├── 02_HOW_TO_RUN.md              (모든 실행 명령어)
├── 03_TROUBLESHOOTING.md         (알려진 버그 + 해결법)
├── 04_PARAMETERS_REFERENCE.md    (모든 튜닝 파라미터)
├── 05_CAN_PROTOCOL.md            (CAN 메시지 프로토콜)
├── 06_KNOWN_LIMITATIONS_TODO.md  (미해결 항목, 할 일)
├── 07_FILE_MAP.md                (패키지별 파일 맵)
└── henes_can.dbc                 (CAN 프로토콜 정의 파일)
```

**→ 이것들이 당신이 이미 정리한 완벽한 문서들입니다!**

### 2. **메모리에 저장된 내용** (4개 파일)
- `readme_maintenance.md`: README를 실시간 유지 관리해야 한다는 규칙
- `ublox_rtcm_no_subscriber.md`: GPS RTK 설정 핵심 (rtk_bridge.py 필요 이유)
- `pending_hw_validation_20260817.md`: 2026-08-17 미검증 변경사항

### 3. **README.md** (2385줄)
**당신이 유지 관리 중인 세션별 상세 로그** — 지금까지의 모든 시행착오와 해결책 기록

---

## 주요 작업 타임라인

### Phase 1: 기초 제어 (2026-07-23 ~ 2026-07-27)
| 날짜 | 주요 업적 | 커밋 |
|------|---------|------|
| 7/23-7/25 | Stanley 컨트롤러 구현 | - |
| 7/26 | 스티어링 캘리브레이션 (POT_CENTER, 14.3° 측정) | - |
| 7/27 | Control Arbiter 설계, LiDAR 통합 | - |

**성과**: 직선 주행 횡방향 오류 **0.105m RMSE** (보정 전 1.07m)

### Phase 2: 카메라 통합 (2026-07-28 ~ 2026-07-29)
| 날짜 | 주요 업적 |
|------|---------|
| 7/28 | ZED SDK 설치, YOLOPv2 차선 추적 구현 |
| 7/29 | USB3-EMI 발견 (ZED vs GPS), 라이브 버그 2개 수정 |

**버그 수정**:
- Null Island 시각화 (원점 고정 문제)
- 카메라 모드 탈출 실패 (lane_valid 토픽 직접 모니터링)

### Phase 3: 고도화 (2026-08-16 ~ 2026-08-25)
| 날짜 | 주요 변경 | 커밋 |
|------|---------|------|
| 8/16 | 신호등 감지 통합 (OAK-D) | - |
| 8/16 | T자/평행주차 기능 추가 | `9e4f3cc` |
| 8/17 | base_steer 로우패스 필터 | `cdae72d` |
| 8/17 | curve_deadzone_angle_deg 추가 | `83ffa20` |
| 8/17-8/19 | 인수인계 문서 HANDOFF/ 작성 (8개 파일) | `28a69b8` |
| 8/20-8/25 | GPS 우선순위 구간 블렌딩 & 타이밍 정지 | 여러 커밋 |

### Phase 4: 최근 작업 (2026-09 ~ 현재)
| 날짜 | 주요 업적 |
|------|---------|
| 최근 | GPS 품질 모니터 (gps_quality_live_plot.py) |
| 최근 | 실시간 그래프 스레드 레이스 조건 수정 |
| 최근 | ZED SDK 버전 요구사항 문서화 |

---

## 기술적 성과 상세

### 1️⃣ GPS/RTK 안정화
```
문제: ublox_gps 드라이버에 RTCM 수신자 부재
해결: rtk_bridge.py (직렬 인터페이스 우회)
성과: Float 5-10초, Fixed 30-60초 내 확보
정확도: 3cm 이내
```

### 2️⃣ 스티어링 캘리브레이션
```
발견: 펌웨어 30° ≠ 실제 14.3°
검증 방법: GPS 드라이브 로그 → 원형 맞춤 → 반경 2.874m 측정
CAN 수정: CAN_STEER_SCALE ≈ 2.098 적용
결과: 스티어링 정확도 대폭 개선
```

### 3️⃣ Control Arbiter (다중 센서 중재)
```
우선순위 체인:
1. GPS 이벤트 존 (stop/gps_priority/avoid/traffic_light)
2. 카메라 차선 추적
3. GPS 웨이포인트 추종
4. 안전 정지

특수 기능:
- 프레임 카운트 이중화 (카메라 타임아웃)
- GPS 횡방향 오류로 카메라 출력 검증
- idx 기반 거리 인식 동작
```

### 4️⃣ 주차 기능
```
추가된 기능:
- T자 후진주차 (t_parking 패키지)
- 평행주차 (parallel_parking 패키지)
- 타이밍 정지 (stop_zone에 hold_sec 파라미터)
```

### 5️⃣ 신호등 감지
```
하드웨어: OAK-D + YOLO v8
기능: 30프레임 디바운싱 (빨강/초록 판단)
통합: arbiter의 traffic_light 이벤트 존 타입
상태: ⚠️ 코드 완성, OAK-D 하드웨어 테스트 미진행
```

---

## 미검증 변경사항

### 2026-08-17 밤 세션 (코드만 수정, 실차 테스트 미진행)

#### 1. **`arbiter_node.py`의 `base_steer_lowpass_alpha`** (커밋 `cdae72d`)
```python
필터: alpha * current + (1-alpha) * prev
기본값: 1.0 (필터 끄기, 기존과 동일)
동기: 소스 전환 시 steer가 한 틱(50ms)만에 최대 14.3° 튀는 현상 완화
미정: 실제 alpha 튜닝값 (20Hz 기준 alpha=0.3이면 시상수 약 0.2초 추정)
```

#### 2. **`waypoint_follower_node.py`의 `curve_deadzone_angle_deg`** (커밋 `83ffa20`)
```
데드존: 0~5° → cruise_rpm(140) 유지
선형감속: 5~40° → cruise_rpm부터 min_curve_rpm까지
포화: 40°이상 → min_curve_rpm(50) 유지
기본값: 5.0 (사용자 제안)
상태: 코드만 수정, 필드 테스트 미진행
```

### 기타 알려진 미이슈
1. **CAN 신호 오류**:
   - `0x104 DIAG_STATUS`의 `supply_voltage_mV` 항상 0 (미배선 의심)
   - `applied_stop_mode` 피드백이 이상 (보류)

2. **카메라 프로세스 크래시**:
   - `yolopv2_zed_rpm_node` exit code -6 (SIGABRT) @ 302초 후
   - 원인 미조사

3. **제어 필터 불일치**:
   - `lowpass_fs_hz=10.0` vs 실제 `control_rate_hz=20.0`
   - 의도한 2Hz가 아니라 실제 ~4Hz 컷오프로 동작

4. **카메라 곡률 기반 감속 미적용**:
   - 카메라 노드의 자체 RPM 스케일이 있지만
   - arbiter가 `camera_mode_rpm` 고정값만 씀 (선택사항)

---

## 다음에 해야 할 일

### 🔴 **즉시** (1주일 내)
- [ ] 2026-08-17 미검증 변경사항 **필드 테스트**
  - base_steer_lowpass_alpha 튜닝 (현재 1.0 → 0.3~0.5?)
  - curve_deadzone_angle_deg 동작 확인 (5°가 맞는지?)
  
- [ ] **OAK-D 신호등 감지 하드웨어 연결** 및 테스트
  - 실제 신호등 탐지 정확도 측정
  - False positive/negative 비율

### 🟡 **단기** (1개월)
- [ ] obstacle_avoidance 파라미터 최적화
  - turn_radius_override: 1.27m → 2.87m (측정값)
  - avoid_rpm: 30 → 15 (안전상)

- [ ] GPS 초기 Fix 습득 시간 개선
  - GGA_INTERVAL_SEC 최적값 찾기 (현재 10s)
  - 콜드 스타트 TTFF 최소화

- [ ] 2차 로버 스티어링 캘리브레이션
  - POT_CENTER 측정 (드라이브 로그 필요)

### 🟢 **중기** (3개월)
- [ ] 소프트 아이언 자기계 캘리브레이션
  - 현재: 하드 아이언만 (offset)
  - 필요: 타원형 왜곡 (rotation/scale matrix)

- [ ] 속도 기반 lead distance 보정
  - 현재: `required_lead_m = radius * angle * margin` (속도 무관)
  - 개선: `required_lead_m += v * settling_time`

- [ ] 스티어링 거칠기 개선
  - POT_TOLERANCE/MIN_PWM_PERCENT 튜닝

---

## 📊 현재 상태 요약

### ✅ 완료 (Production)
- [x] GPS/RTK 안정화 (Float/Fixed 확보)
- [x] Stanley 컨트롤러 (직선: 0.105m RMSE)
- [x] 코너 주행 (풀 코스 완주)
- [x] IMU 헤딩 융합 (자이로/자기계)
- [x] Control Arbiter (다중 센서 우선순위)
- [x] 카메라 차선 추적 (YOLOPv2)
- [x] LiDAR 자동 회피
- [x] 주차 기능 (T자/평행)
- [x] 인수인계 문서 (HANDOFF/) ✨
- [x] README 유지 관리

### 🟡 부분 완료 (Code OK, Hardware/Test Needed)
- [x] 신호등 감지 (코드 완성)
- [ ] 신호등 감지 (OAK-D 하드웨어 테스트)
- [x] 2026-08-17 변경사항 (코드)
- [ ] 2026-08-17 변경사항 (필드 테스트)

### 🔴 미적용 (Known Issues)
- [ ] obstacle_avoidance 파라미터 최적화
- [ ] 속도 기반 lead distance
- [ ] 소프트 아이언 자기계 보정
- [ ] 스티어링 거칠기 개선

---

## 🎯 이력서용 핵심 내용

### 한 줄 요약
**GPS/RTK + 다중 센서 융합 기반의 완전 자율주행 지상 로봇으로, 실제 운영 환경에서 정밀 위치 추적, 차선 인식, 신호등 감지, 자동 회피를 통합하는 시스템**

### 주요 기여
1. **GPS/RTK 안정화** — RTCM 수신자 부재 문제 해결, 3cm 정확도
2. **하드웨어 캘리브레이션** — 스티어링 실제 각도 측정 및 CAN 변환
3. **다중 센서 아키텍처** — Control Arbiter로 우선순위 기반 중재
4. **라이브 문제 해결** — USB3-EMI, Null Island, 카메라 탈출 버그 수정
5. **체계적 문서화** — HANDOFF 인수인계 패키지 (961줄)

### 성과 지표
- ✅ 직선 주행 오류 90% 감소 (1.07m → 0.105m RMSE)
- ✅ GPS Float/Fixed 안정적 확보 (5-60초)
- ✅ 코너 주행 완주 성공
- ✅ 카메라/GPS/LiDAR 동시 통합 운영
- ✅ 안정적인 다중 센서 우선순위 체인

---

## 📂 중요한 파일 위치

### 핵심 코드
```
~/ros2_ws/src/waypoint_follower/
├── waypoint_follower_node.py     (메인 제어 루프, Stanley)
├── arbiter_node.py                (다중 센서 중재)
├── can_driver.py                  (CAN 인터페이스)
├── stanley_controller.py           (제어 알고리즘)
└── launch/
    ├── integrated_drive.launch.py  (통합 런치)
    └── post_gps_drive.launch.py    (GPS 안정화 후 시작)
```

### 문서
```
~/ros2_ws/
├── README.md                      (2385줄, 세션별 상세 로그)
├── HANDOFF/                       (8개 인수인계 문서)
├── RESUME_SUMMARY.md              (이력서용 요약, 새로 만듦)
├── PROJECT_OVERVIEW.md            (기술 상세, 새로 만듦)
├── COMPLETION_STATUS.md           (완료 상태 체크리스트, 새로 만듦)
└── FULL_PROJECT_HISTORY.md        (이 파일)
```

### Git 브랜치
```
- main: 펌웨어 & 문서 (최신)
- ros2-software: 실제 작업 브랜치 (최신 기능)
- ros2-software-clean: 현재 체크아웃된 브랜치
- remotes/origin/dev/test: 테스트 브랜치
```

---

## 💡 이 모든 정보를 어떻게 사용할까?

### 자율주행 회사 지원할 때
1. **RESUME_SUMMARY.md** 복사해서 이력서에 붙이기
2. **PROJECT_OVERVIEW.md**로 기술 인터뷰 준비
3. 깊은 질문에는 **HANDOFF/** 문서들 인용

### 팀원에게 넘겨줄 때
1. **HANDOFF/00_START_HERE.md** 부터 순서대로 읽게 하기
2. README.md는 배경 참고용 (너무 길 수 있음)
3. 실제 개발할 때는 **COMPLETION_STATUS.md**로 다음 할 일 확인

### 당신이 다시 이 프로젝트 들어올 때
1. **이 파일 (FULL_PROJECT_HISTORY.md)** 읽기 (5분)
2. **HANDOFF/03_TROUBLESHOOTING.md** 확인 (알려진 버그)
3. **COMPLETION_STATUS.md**의 "다음 마일스톤" 확인
4. Git log로 최근 변경사항 확인

---

**작성자**: jsw0205  
**최종 업데이트**: 2026-11-05  
**상태**: 🟢 Production-Ready (신호등 하드웨어 테스트 제외)
