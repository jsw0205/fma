# 프로젝트 완료 상태 추적

## 📊 전체 진행률: ~85%

---

## 🟢 기능 완료 (Production-Ready)

### GPS/RTK 시스템
- [x] u-blox ZED-F9P 드라이버 통합
- [x] NTRIP RTCM 직렬 릴레이 (rtk_bridge.py)
- [x] USB 장치 안정화 (by-id 심볼릭 링크)
- [x] Float/Fixed RTK 안정적 확보
- [x] 상태 모니터링 및 진단 (status_check.sh)

**성과**: 
- Float: ~5-10초 (맑은 날씨, 실외)
- Fixed: ~30-60초 (위치 및 신호 강도 의존)

### 핵심 제어 시스템
- [x] Stanley 컨트롤러 구현
- [x] 거리 기반 헤딩 계산 (heading_lookback_m)
- [x] 곡률 기반 RPM 자동 감속
- [x] 물리적 가능성 검증 (코너 풀 락)
- [x] GPS 속도 계산 버그 수정 (timestamp 기반)
- [x] S-커브 방향 감지 버그 수정
- [x] 직선 주행: 횡방향 오류 **0.105m RMSE** ✨
- [x] 코너 주행: 풀 코스 완주 ✨

### 스티어링 캘리브레이션
- [x] POT_CENTER 재측정 및 적용
- [x] 실제 최대 스티어링 각도 측정 (14.3°)
- [x] CAN 스케일 변환 계수 구현 (CAN_STEER_SCALE ≈ 2.098)
- [x] 하드웨어 검증 및 라이브 테스트

**성과**:
- 보정 전: 횡방향 오류 1.07m RMSE
- 보정 후: 횡방향 오류 0.105m RMSE (10배 개선) 🎯

### IMU/자기계 통합
- [x] HandsFree HFI-A9 드라이버 클론 및 통합
- [x] 자이로 통합 (GPS 수정 간 보간)
- [x] 자기계 기반 절대 헤딩
- [x] 자기 편각 보정 (-8.0° for SK)
- [x] 하드 아이언 캘리브레이션 도구 (mag_calibrate.py)
- [x] 자이로 드리프트 벤치 테스트
- [x] NumPy 호환성 해결

**성과**:
- 정적 자이로 오차: ±0.3° (10분 벤치)
- 정지 상태 헤딩: 자기계로 즉시 부트스트랩

### 다중 센서 제어 통합 (Control Arbiter)
- [x] 우선순위 기반 중재 아키텍처
- [x] GPS 이벤트 존 시스템 (stop, gps_priority, avoid, traffic_light)
- [x] 카메라 프레임 카운트 이중화
- [x] 타임아웃 기반 데드맨 스위치
- [x] GPS 횡방향 오류 기반 카메라 검증
- [x] 라이브 테스트 중 버그 발견 및 수정
  - Null Island 시각화 버그 (원점 고정)
  - 카메라 탈출 실패 (NaN 검사 → lane_valid 토픽)

### 카메라 시스템
- [x] ZED SDK 5.4.1 설치 및 CUDA 호환성
- [x] zed-ros2-wrapper 빌드
- [x] ZED2i 카메라 통합
- [x] YOLOPv2 모델 로드
- [x] CPU vs GPU 추론 선택 (기본 GPU, default="0")
- [x] setup.cfg 누락 버그 수정 (console_scripts 경로)
- [x] 단일 차선 가시성 처리 (EMA 학습)
- [x] 좌/우 현수막 hysteresis
- [x] 곡률 기반 자동 감속
- [x] FPS 캡 (기본 50fps)
- [x] NumPy<2 호환성 해결

**성과**:
- yolopv2_zed_rpm_node 성능: ~70fps (GPU)
- 차선 추적 오류: ~2-5° 스티어링 정상 범위

### LiDAR 자동 회피
- [x] obstacle_avoidance 통합
- [x] arbiter와의 인터페이스 설계
- [x] 상태 머신 (CLEAR → AVOID → PASS → RETURN)
- [x] 우선순위 체인 구현

**문제**: 
- ⚠️ turn_radius_override 미적용 (이론값 vs 측정값)
- ⚠️ avoid_rpm > cruise_rpm (역순서)

### 신호등 감지
- [x] OAK-D + YOLO 패키지 구성
- [x] depthai v2 API 핸들링 (pin <3)
- [x] 30프레임 디바운싱 로직
- [x] 백그라운드 추론 스레드
- [x] 안전 실패 (하드웨어 부재 시 우아한 비활성화)
- [x] arbiter 통합 (traffic_light 이벤트 존 타입)
- [x] 거리 인식 동작 (접근 시 감속, 정지선 시 정지/진행)
- [x] ultralytics 의존성 해결 (numpy<2, opencv-python 제거)

**상태**: ⚠️ 코드 완성, 하드웨어 테스트 미진행
- [ ] 실제 OAK-D 연결 후 신호등 탐지 정확도 검증
- [ ] 필드 테스트 (실제 신호등 환경)

### 실시간 문제 해결
- [x] GPS vs ZED USB3 EMI 발견 및 해결
  - 원인: ZED2i 1-6GHz 간섭 → GPS L1 SNR 저하
  - 해결: 물리적 케이블 분리
  - 검증: Float → Fixed 진행 성공
  
- [x] GPS `num_sv=0` 진단
  - 가설 1 (USB 컨텐션) 배제
  - 가설 2 (수신기 손상) 배제 (UBX-MON-HW 확인)
  - 실제 원인: 일시적 냉 시작 또는 전원 재부팅
  
- [x] Launch 파라미터 타입 안정성
  - LaunchConfiguration → ParameterValue 래핑
  - DOUBLE/BOOL 명시적 타입 선언

### 개발 도구 및 유틸리티
- [x] 웨이포인트 레코더 노드
- [x] 웨이포인트 추적 노드
- [x] matplotlib 기반 시각화 (mpl_viz_node)
- [x] GPS 품질 라이브 플롯 (간섭 테스트)
- [x] 상태 확인 스크립트 (status_check.sh)
- [x] 자기계 캘리브레이션 도구
- [x] 자이로 드리프트 테스트 도구

---

## 🟡 부분 완료 (Need Field Validation)

### 신호등 감지 하드웨어 테스트
- [x] 코드 통합 및 단위 테스트
- [ ] **OAK-D 물리적 연결**
- [ ] **실제 신호등 탐지 정확도 (%) 측정**
- [ ] **False positive 비율 측정**
- [ ] 필드 환경에서 빛 조건에 따른 성능
- [ ] 여러 신호등 동시 감지 시나리오

### 고도화된 제어 기능
- [ ] 속도 기반 lead distance 보정
  - 현재: 순수 기하학적 (속도 무관)
  - 권장: `required_lead_m += v * settling_time`
  
- [ ] 소프트 아이언 자기계 캘리브레이션
  - 현재: 하드 아이언만 (offset)
  - 필요: 타원형 왜곡 (rotation/scale matrix)
  
- [ ] 스티어링 거칠기 개선
  - POT_TOLERANCE → MIN_PWM_PERCENT 튜닝
  - Bang-bang jitter 완화

### 초기 Fix 습득 최적화
- [x] RTK-RTCM32 vs VRS 선택 (→ RTK-RTCM32 선택)
- [ ] GGA_INTERVAL_SEC 튜닝 (현재 10s, 실험 대기)
- [ ] 콜드 스타트 TTFF (Time To First Fix) 최소화 연구

---

## 🔴 미적용 (Known Technical Debt)

### obstacle_avoidance 파라미터
- `turn_radius_override`: 이론값 1.27m → 측정값 2.87m
  - 현재: 스티어링 각도 이론화 (steering understates)
  - 영향: 장애물 회피 마진 과소 추정
  - **우선순위**: 중 (필드 테스트에서 회피 실패 없었음)

- `avoid_rpm`: 현재 30 → 권장 15
  - 현재: 회피 중 고속 (위험)
  - 권장: 전체 회피 스테이트 머신 저속 (안전)
  - **우선순위**: 낮 (S-커브 테스트 코스만 사용)

### 제어 알고리즘 미구현
- 글로벌 가장 가까운 웨이포인트 최적화
  - 현재: 매 사이클 전체 경로 검색
  - 문제: 자기 교차로에서 target_idx 점프 위험
  - 제안: 첫 활성화 시 전체 검색, 이후 윈도우 검색
  - **우선순위**: 낮 (구체적 실패 사례 없음)

---

## 📋 테스트 및 검증 현황

### ✅ 완료된 테스트
| 항목 | 환경 | 결과 |
|------|------|------|
| GPS Float/Fixed 확보 | 실외, 맑은 날씨 | ✅ 성공 |
| 직선 주행 | 테스트 코스 | ✅ 0.105m RMSE |
| 코너 주행 | 테스트 코스 | ✅ 풀 코스 완주 |
| IMU 자이로 | 벤치 테스트 | ✅ ±0.3° 오차 |
| 자기계 절대 헤딩 | 벤치 테스트 | ✅ 부팅 시 즉시 |
| ZED2i 이미지 수신 | 실시간 | ✅ ~70fps GPU |
| YOLOPv2 추론 | 실시간 | ✅ 차선 인식 성공 |
| Control Arbiter 우선순위 | 단위 테스트 | ✅ 모든 전환 검증 |
| USB3 EMI 회피 | 필드 테스트 | ✅ 케이블 분리 효과 |
| CAN 스티어링 스케일 | 라이브 드라이브 | ✅ 14.3° 정확성 |
| LiDAR 자동 회피 | S-커브 테스트 | ✅ 상태 머신 작동 |
| 신호등 감지 (코드) | 단위 테스트 | ✅ 논리 검증 |

### 🟡 부분 테스트
| 항목 | 현황 | 필요 |
|------|------|------|
| 신호등 감지 (하드웨어) | 코드만 완성 | OAK-D + 필드 테스트 |
| 스티어링 우측 방향 | 좌측만 검증 | 우측 대칭성 확인 |
| 2차 로버 캘리브레이션 | - | 드라이브 로그 필요 |

### ❌ 미검증
| 항목 | 이유 |
|------|------|
| 악천후 (비, 안개) GPS 성능 | 테스트 기회 부재 |
| 고속 주행 (10+ km/h) | 차량 테스트 코스 속도 제한 |
| 다중 신호등 환경 | OAK-D 미연결 |

---

## 🎯 다음 마일스톤

### Phase 1: 현재 (Nov 2026) ✅ 완료
- [x] 모든 기본 기능 통합 및 라이브 테스트
- [x] 문서화 정리 완료
- [x] 팀원 인수인계 가이드 (HANDOFF/ 8개 파일)

### Phase 2: 단기 (Nov-Dec 2026)
- [ ] OAK-D 신호등 감지 필드 테스트
- [ ] obstacle_avoidance 파라미터 최적화
- [ ] 2차 로버 스티어링 캘리브레이션

### Phase 3: 중기 (Jan 2027+)
- [ ] 소프트 아이언 자기계 캘리브레이션
- [ ] 속도 기반 lead distance 보정
- [ ] 악천후 성능 테스트

### Phase 4: 장기 (향후)
- [ ] 고속 자율주행 (10+ km/h)
- [ ] 복합 날씨 환경 테스트
- [ ] 실제 교통 환경 운영

---

## 📝 변경 이력

| 날짜 | 버전 | 주요 변경 |
|------|------|---------|
| 2026-07-25 | v0.3 | Stanley 컨트롤러 초기 구현 |
| 2026-07-26 | v0.4 | 스티어링 캘리브레이션 (POT_CENTER, max angle) |
| 2026-07-27 | v0.5 | Control Arbiter 추가, 장애물 회피 통합 |
| 2026-07-28 | v0.6 | ZED SDK, YOLOPv2 통합, 신호등 감지 코드 (하드웨어 미테스트) |
| 2026-07-29 | v0.7 | USB3-EMI 확인 및 해결, Null Island 버그 수정, 카메라 탈출 수정 |
| 2026-08-XX | v0.8 | 문서화 및 팀원 인수인계 준비 |

---

## 🚀 성과 요약

```
시작:     GPS 한 줄, 웨이포인트 따라가기 (불안정)
현재:     GPS/RTK + IMU + 카메라 + LiDAR 융합, 안정적 자율주행
개선율:   직선 주행 오류 90% 감소 (1.07m → 0.105m)
검증:     라이브 환경에서 다중 센서 우선순위 체인 완벽 작동
```

---

**마지막 업데이트**: 2026-11-26  
**담당자**: jsw0205  
**상태**: 🟢 Production-Ready (신호등 하드웨어 테스트 제외)

## 🔄 최근 개선사항 (2026-11-05 이후)
- GPS 품질 모니터링 노드 추가 (`gps_quality_live_plot.py`) - EMI 차폐 테스트용
- 스레드 레이스 컨디션 버그 수정 (실시간 그래프)
- 헤딩 계산 근본 수정 (EMA 블렌딩 + 거리가중 버퍼)
- gps_priority 존 블렌딩 최적화 (정착 시간 단축)
- CAN 프로토콜 확장 (0x204 GPS_NAV_STATUS 메시지)
- T자/평행주차 기능 통합
- ZED SDK 버전 요구사항 문서화
