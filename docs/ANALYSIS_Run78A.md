# Run78A 수정 전 분석 (기준값)

- 분석 대상: `TT02_Run78A_source.tar.gz`, `Run78A_control_mission.zip`(run.csv, scan.csv, scan_stamps71.csv, perf75.json, tegrastats62.log), `Run78A_replay.zip`(inputs71.jsonl, replay71.jsonl)
- 분석 도구: `tools/analysis/*.py` (오프라인 Python, 실시간 경로 아님)
- 구분: 아래 수치는 모두 **기록 기반 분석**(Run78A 실주행 로그)임. 합성 시뮬레이션·Jetson 실차 검증 아님.

## 1. 실행 구조 (launch 기준)

| 노드 | 언어 | 비고 |
|---|---|---|
| usb_cam | C++ | 1280×720 mjpeg2rgb 30fps, /image_raw (프로세스 간 2.7MB/frame 전달) |
| rplidar_node | C++ | 460800bps, 10Hz |
| tt02_hw/hw_driver_node | C++ | PCA9685, 엔코더, `/vehicle/motion71` 추측항법 |
| tt02_autonomy/perception74 | **Python** | 차선 seg + 표지판 YOLO(Ultralytics), 마스크 후처리·차선 추출·정지선 검출 모두 Python |
| obstacle_gap_node | **Python** | LiDAR 장애물/갭 |
| mission_manager_node | **Python** 1289줄 | 미션 상태머신, 경로 생성(lattice local58, corner_track, branch, cones…), ctypes로 C++ 라이브러리 일부 호출 |
| speed_controller61 / pure_pursuit61 | C++ | 50Hz 속도 PI, 30Hz 조향(geometric_track FF+FB) |
| telemetry_node | **Python** | 기록 |

- overlay 5단(run73~78) + `TT02_CORE_LIB` 등 환경변수로 .so 경로 지정 → 실행 경로 추적 곤란.
- 차선→미션: `/lane/control_bundle`(JSON ~15KB), `/lane/road_bundle`(JSON ~19KB) std_msgs/String. 매 프레임 직렬화/역직렬화.
- C++ 전환 비율: 런타임 경로 기준 인식 후처리·미션·경로계획 전부 Python. 기존 C++는 운동학·조향·속도·하드웨어·일부 충돌검사(ctypes)뿐.

## 2. 성능 기준값 (perf75.json, Run78A 실주행)

| 항목 | 중앙값 | P95 | P99 | 최대 | 비고 |
|---|---|---|---|---|---|
| 차선 발행 간격 (ms) | 113.8 | 222 | 324 | 615 | ≈8.8Hz |
| 촬영→차선 발행 (ms) | 157.6 | 233.7 | – | – | |
| 프레임 수신→발행 (ms) | 86.8 | – | – | – | |
| 카메라 촬영→수신 (ms) | 평균 44 | | | | usb_cam→DDS |
| BEV+변환 (ms) | 평균 16.5 | | | | |
| YOLO predict (ms) | 평균 26.9 | | | | |
| CPU 마스크 처리 (ms) | 평균 10.9 | | | | |
| 형상(차선 추출) (ms) | 평균 26.5 | | | | |
| 차선 프레임 교체(폐기)율 | 30% | | | | |
| 표지판 발행 간격 (ms) | 160 | | | | |
| 조향 명령 시 차선 참조 나이 (ms) | 275 | 1931 | | | |
| PCA9685 쓰기 (ms) | 평균 2 | 8.4 | | | |
| 계획→조향 명령 (ms) | 19 | | | | |

- tegrastats: CPU 6코어 70~100%, GR3D 1~17% → **CPU 병목**(GPU 아님).

## 3. 미션 루프·센서 나이 (timing_analysis.py)

| 항목 | 중앙값 | P95 | P99 | 최대 |
|---|---|---|---|---|
| 미션 tick 간격 (ms) | 50 | 66.6 | 127.5 | 307.6 |
| 계획 시점 scan age (ms) | 156.8 | 207 | – | – |
| 제어기 측 계획 scan age (ms) | 187.9 | 248.6 | – | 409.8 |
| 횡단보도 구간 tick 간격 P95 (ms) | | 150.8 | | |
| 일반 구간 tick 간격 P95 (ms) | | 74.4 | | |

- 제어기 측 scan age 300ms 초과 23샘플. LiDAR 주기 100ms.

## 4. 반복 제동 (brake_analysis.py, 50Hz 제어기 트레이스)

- 제동 펄스(brake_us 1350 출력 구간) **13회** — Codex 결론과 일치 확인.
  - **8회**: 계획 target>0(정상 전진)인데 계획에 묶인 scan age 301.6~324.1ms → `permission()` 거부 → 제동. 시각 25.74, 29.74, 42.95, 43.03, 43.34, 43.84, 44.04(13샘플), 60.02s. 이 중 5회가 횡단보도 접근(42.9~44.1s).
  - 3회: gap58_no_route (장애물 경로 없음)
  - 2회: local58_scan_expired
- 구조적 원인: 안전 판정이 "계획에 첨부된 스캔의 나이"에 묶여 있어, Python 미션 루프 지연이 곧 제동이 됨. 최신 스캔으로 현재 경로를 재검증하는 독립 경로가 없음.

## 5. 횡단보도 움찔거림 원인 (run.csv 40.5~50s)

1. 계획-LiDAR 결합 인가 실패 → 1350us 제동 펄스 → 속도 PI 적분기·v_ref 리셋 → v_meas 0.07m/s까지 저하 후 재가속.
2. 남은 거리(remaining)가 새 정지선 관측 프레임에서만 갱신(샘플-홀드). 프레임 사이에는 엔코더 진행량이 반영되지 않음.
3. 정지 속도 프로파일이 계단형: 0.25m/s를 rem≈0.07m까지 유지 → 0.12 → 0 + 제동.
4. 저속 구간 미션 tick 지터 증가(P95 150.8ms) — 정지선 검출(Python) 부하 + CPU 포화.
- 최종 정지: stop_pred 0.369m, 범퍼-정지선 간격 ≈5.9cm(odometry 기준, 목표 5cm).
- 정지 후 반대편 선(0.886~0.904m) 검출되었으나 lock 유지(정상).

## 6. 장애물 구간 실패 (odo ≈13~15.3m, 54~75s)

- 진입 lane2, 첫 장애물 (1.19, −0.21), 목표 lane3(우측) 선택.
- 62.57s 후속 장애물 lane3 점유 → 65.3s 후보 65개 중 63개 충돌 → infeasible → 72.5s까지 정지 → mode off → DONE.
- **근본 원인 후보(검증됨)**: 741개 스캔 전부에서 차량 고정 좌표 점군 존재
  - x 0.13~0.23, y +0.15~0.19 (차체 좌측 외부 ≈8cm, 프레임 비율 ≥0.98) → 차체 부착물/케이블 반사로 추정
  - x 0.07~0.11, |y|≤0.05 (차체 내부, 기존 retreat 로직으로 무시됨)
  - `collision.drop_self_points`는 footprint+0.02m만 제거 → 좌측 점군이 정적 장애물로 남아 **좌측 후보 전부 기각**. 65.3s 객체 목록 `[0.17,0.18,0.16]`과 일치. 첫 목표 우측 선택도 이것으로 설명 가능.
- lattice(local58): 후보 수십 개 생성·검증, 매 tick 재생성, 목표 차로 변경 히스테리시스 약함.
- odometry heading 드리프트: PWM 곡률 적분(IMU 없음) → 월드 등록 시 차선이 부채꼴로 퍼짐. 장거리 월드 고정 지도는 부적합 → **국부(로컬) 모델 + 최신 관측 우선**이 맞음.

## 7. Run80 대응 요약

| 원인 | Run80 대응 |
|---|---|
| 계획-스캔 결합 인가 | 독립 C++ SafetySupervisor: 최신 스캔 + 현재 자세로 변환한 확정 경로 + 실제 제어법칙 rollout 재검증 (유효시간 완화 없음) |
| Python 미션 루프 지터 | 미션·계획 C++ 단일 프로세스, 제어 스레드 분리 |
| 정지거리 샘플-홀드 | 정지선을 odom 좌표로 추적, 매 제어 tick 자세로 남은거리 갱신 |
| 계단형 정지 프로파일 | 연속 감속 프로파일 + 정지 직전 제동 펄스 금지 + 저속 PI 적분 유지 |
| 자기 차체 점군 | 설정 가능한 self-mask 폴리곤 + 오프라인 자동 도출 도구 |
| lattice 다수 후보 | 차로 점유 기반 목표 차로 선택 + 단일 연속곡률 차로변경 경로 + 기존 경로 유지 |
| JSON 번들 | typed ROS2 메시지 / 프로세스 내부 직접 전달 |
