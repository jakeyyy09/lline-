# TT-02 Run80 아키텍처·결과 보고

- 작성일: 2026-12-10 (R2 개정: 2026-12-11, 외부 검토 1~8항 반영 / R3 개정: 2026-12-11, 독립 검토 1~7항 반영 / R3.1 개정: 2026-12-11, 실차 기록 반영 / R3.1a: 2026-12-11, 증분 업데이트 도구 / R3.1b: 2026-12-11, 원호 추종 중 장애물 진입 규칙 통일 / R3.1c: 2026-12-11, 카메라 장애물 반영·원래 차로 복귀)
- 대상: Run78A → Run80 공통 플랫폼 리팩터링
- R2 단계별 상세: `docs/PROGRESS_R2.md`, `docs/results/R2_A~E_*.txt`
- R3 상세: `docs/PROGRESS_R3.md`, `docs/results/R3_fixes.txt`, `R3_final_regression.txt`, `R3_pre_*_6391abc.txt`
- 검증 구분 표기
  - **[기록]** Run78A 실주행 로그 재현
  - **[합성]** x86 합성 시뮬레이션·단위시험
  - **[미검증]** Jetson·ROS2·CUDA·TensorRT·하드웨어·실차에서 확인하지 못한 항목

---

## R2 개정 요약 (검토 반영, 본문 해당 절도 갱신)

| 단계 | 내용 | 시험 (수정 전 → 후) |
|---|---|---|
| A 안전 결함 | free_distance 차체 내부점·여유 침범, 앞범퍼 앞 점 보존, 스캔 유효성(광선·반사 수), 입력 시각 역행 거부, 스캔-자세 보간 결합(외삽 없음), 도로 모델 유효 1.2 s·1.0 m [가정], 주행 허가 세대 관리(stop 후 start 재출발: 허가·이전 계획 폐기, 최신 센서 확인), 주차 개루프 안전검사 | test_safety_core 13 FAIL → 0, TSan 2건 → 0 |
| B 미션 모듈화 | PathMission 인터페이스 1개 + 미션 클래스(LaneFollow/Obstacle/Cones/Branch/Parking/SlowZone/StopLine/Done), MissionBoard 공유, MissionSequencer·중복 시험 경로 제거 | test_drive 수치 동일 |
| C G2 연결기·PathArbiter | 동등 후보 기존 경로 유지, 같은 통로 내 조향 점프 시 G2(5차 Hermite) 연결 후보 검토, 미션별 verify | test_g2 6 FAIL → 0, 경로 승인 약 1/4~1/8 |
| D 갈림길 | V자 판단과 A/B 방향 판단 분리, 기본 방향 삭제, 방향 미확인 시 꼭짓점 앞 정지·재탐색, 점선쌍·장애물 입구 V 오인 거부, 카메라-LiDAR 장애물 매칭 | test_branch 8 FAIL → 0 |
| E 장애물 회피 | 곡선·차선/자세 잡음·스캔 시각 오차·점선 미관측 시험 추가, 진입/종료 판정 통일, 기준선 평활, 흰 점선 경계 옆 차로 통로 | test_obstacle 8 FAIL → 0 (16종) |
| F 설치·로그 | ROS_DOMAIN_ID=77, start/stop alias 충돌 방지(run80_start/run80_stop 병행), `colcon --base-paths src`, `status80`(준비 상태·dry_run), start/stop 수락·거부 사유 표시, DriveState path_x/y·drive.csv 기록, 실행 파라미터 사본 로그 보존 | lane_straight 경로 게시 0 → 386틱 |

- 모든 시험은 x86 합성 시뮬레이션이며 주행 성공을 의미하지 않습니다. ROS2·Jetson·CUDA·TensorRT·실차는 [미검증]입니다(§9.3).

## R3.1c 개정 요약 (실차 기록 run80_20261211_223520, 회피 후 3차로 정지)

- 원인: 낮은 상자 2를 LiDAR가 0.92 m에서야 검출(카메라는 약 2 m부터 검출), 계획기가 현재 차로 유지 비용으로 3차로에 남아 통과 공간 없음 → 정지
- A안: 카메라 obstacle 연속 3회 검출을 world 추적, 위치오차(err0 + err_k·거리)를 반영한 시선 방향 직사각형 가상 점유로 막힘 판정(오차 전체)·회피 계획(오차 x .5)에 반영. LiDAR 군집과 1:1 연결되면 실측 위치로 갱신하고 가상 점을 만들지 않음(중복 방지). 안전 검사는 LiDAR 전용 그대로
- B안: 회피 진입 시 원래 차로 기억. 차량 전체가 막힘 지점을 지나고 원래 차로 구간이 비면 CorridorPlanner 현재 차로 선호(w_stay 기준)를 원래 차로로 교체. 강제가 아니라 비용 선호이며, 복귀 경로가 막히면 기존 경로 유지 또는 다른 차로 선택
- 변경 없음: CorridorPlanner DP·비용 구조, 도로 모델, 코너 추종, SafetySupervisor, PathArbiter, 다른 미션, LiDAR 유효시간
- 223520 재생: 여전히 정지(상자 1 앞 조기 무충돌 정지 판정). 실제 간격이 카메라 위치 정밀도보다 좁음. 실차 폐루프 [미검증]
- 상세: `docs/results/R3_1c_fix.txt`

## R3.1b 개정 요약 (실차 기록 run80_20261211_212459, 횡단보도 직후 우코너 정지)

- 증상: 우코너 원호 추종 중 차로 모델 기준 막힘(lane_blocked)으로 OBSTACLE 즉시 진입 → 코너 도중 차량이 차로 모델 corridor 밖(veh_d -0.74 m, 49°)으로 계산되어 회피 계획 실패(vehicle_outside_corridor) → 정지 후 같은 이유로 재계획 실패, 정지 고착. 상자는 약 2.2 m 앞
- 변경(A안만): 원호(Arc) 추종 중에는 lane_blocked·path_blocked 모두 "회피 경로가 계획될 때만 OBSTACLE 진입". 계획 불가면 진입하지 않고 v_block(0.25 m/s) 감속 + 원호 추종 유지, 근접 정지는 기존 SafetySupervisor
  - 막힘 판정이 주기마다 깜빡여도 마지막 확인 후 obstacle_mem_s(2.0 s) 동안 감속 유지, 원호가 끝나면 해제(이후 기존 차로 기준 규칙)
  - 원호 추종 밖(차선 경로 등)의 lane_blocked 진입은 기존과 동일
- 변경 없음: CorridorPlanner, 코너 추종, 차선 생성, 횡단보도, 안전 검사, 다른 미션. B안(계획 실패 시 서행 허용)·C안(차선 모델 투영 변경) 미적용
- 상세: `docs/results/R3_1b_fix.txt`, `R3_1_real_run_20261211_212459.txt`

## R3.1 개정 요약 (실차 기록 run80_20261211_202026, 코너 출구 장애물)

| 항목 | 내용 |
|---|---|
| 문제 [기록] | 우코너 원호 추종 중 원호 위 장애물을 차선 모델 중심선 기준 막힘 판정이 놓침(확폭부 중심선 방향 오차) → 0.85 m에서 늦게 진입, 17.8° 미정렬로 회피 경로 없음, 정지 |
| 수정 | 코너 원호 추종 중에만 추종 경로 기준 막힘(`path_blocked`) 추가. 원호 기준만 막히면 회피 경로가 계획될 때만 진입, 불가 시 0.25 m/s 감속 + 원호 유지(근접 정지는 기존 안전 검사) |
| 기록 | drive.csv: path_blocked, block_s, path_block_s, road_dl/dr, veh_d/h, arb_reject, arb_dev, avoid_reason `probe:<사유>`. scan.csv: range_min/max |
| 검증 | test_path_block 9항목 [합성], 기존 회귀 결과 R3와 동일, 실차 기록 개루프 재생: 085.12 s 감지·감속 → 086.72 s 회피 진입 [재생]. 실차 폐루프 [미검증] |
| 도구 | `tools/replay/replay80` 기록 재생(노드와 같은 설정 로더), `plan_probe` 정지 시점 계획 재현. 설치 시 `~/tt02_run80_ws/tools/replay/`에 빌드 |

- 변경하지 않은 것: CorridorPlanner, 차선 생성, 코너 안쪽선 추종, 횡단보도, SafetySupervisor, PathArbiter 규칙, 실행 명령(run80/start/stop/status80/log80).
- BEV·LiDAR 영상 녹화는 복원하지 않았습니다. 시각화는 주행 후 기록으로 재구성합니다.
- 상세: `docs/results/R3_1_fix.txt`, `R3_1_final_regression.txt`, `R3_real_run_20261211_202026.txt`

## R3 개정 요약 (독립 검토 1~7항, 공통 플랫폼 마무리)

| 항목 | 내용 | 시험 (수정 전 6391abc → 후) |
|---|---|---|
| 1 free_distance | 모든 예측 자세에서 차체 침범(d ≤ 0 또는 여유 미달)을 충돌로 처리. 반환값은 마지막 비침범 자세까지 거리 | R3_free_distance 3건 FAIL → PASS |
| 2 자기차체 필터 | 외곽(front_m/rear_m/half_width) 내부와 self_boxes 만 제거. self_tol 삭제, self_boxes 실측 전 비움. 외곽 밖 3 cm 띠 점 수(n_band) 기록, 확인 도구 `tools/analysis/self_filter_check.py` | 3건 FAIL → PASS |
| 3 LiDAR 유효성 | LaserScan range_min/range_max 밖(inf·NaN·비정상 거리)은 무효 광선 | FAIL → PASS |
| 4 자세 동기화 | 노드 수신 시각(rx)으로 지연 메시지와 시계 초기화 구분. 초기화 시 이력·입력·경로 초기화 + 주행 허가 해제. 스캔 자세 대기 상한 .10 s, 폐기 사유 누계. 스캔 유효 300 ms 는 변경 없음 | 9항목 중 7 FAIL(1~4 합계) → 0 |
| 5 stop-PWM | 계산은 잠금 밖, 게시만 짧은 명령 잠금 안에서 세대 확인(불일치 시 중립). stop 은 래치 후 같은 잠금에서 중립 즉시 게시 | stop 후 >1500 게시 3~8건 → 0, TSan 0 |
| 6 경로 유지 | 회피 기존 경로 우선 유지(재계획 사유: 충돌·여유 미달 즉시, 남은 길이, 경계·끝 정렬 2프레임 연속). 신규 경로는 미션 verify + 추종 가능성 검사 통과 시에만 승인, 실패 시 유효 기존 경로 유지 또는 정지 | test_keep 6 FAIL → 0 |
| 7 공통 설정·시험·기록 | Footprint 단일 출처, 갈림길→장애물 완주 시험, 기존 경로 위 돌발 장애물 시험, ControlState 게시·폐기·스캔 진단 기록 | 신규 시험 PASS |

- 회피경로 승인 횟수 [합성]: single_center 41 → 2, noise_lane_single 126 → 4, run78a_like_noisy 142 → 5, curve_left_noisy 169 → 11. 실차 향상률로 해석하지 않습니다.
- CorridorPlanner, 차선 생성, 코너 안쪽선, 횡단보도 알고리즘과 C++ 구조는 변경하지 않았습니다. 주차는 Run78A와 같이 비활성입니다.
- **명령 순서 보장 범위**: R3는 drive_node가 게시하는 명령 순서(stop 이후 중립 외 명령 0건)까지만 보장합니다. DDS 전달, hw_driver 수신 순서, PCA9685 실제 출력 순서는 보장 범위 밖이며 [미검증]입니다. hw_driver 워치독 0.3 s 중립은 R2와 같습니다.

## 0. 결론 요약 (R1 작성, R2 변경은 위 표)

1. 실시간 경로 전체를 C++로 전환했습니다.
   - 대상: 카메라 수신, BEV, 마스크 후처리, 차선 추출, 코너, 경로 생성·중재, 미션, 안전검사, 속도·조향 제어, 기록
   - 런타임 Python은 YOLO 추론 워커(TensorRT 엔진 실행)와 launch 파일만 남습니다.
2. 미션은 표준 계획(`MissionPlan`: 경로 요청, 속도 상한, 정지 목표)만 출력합니다.
   - 경로 확정은 PathArbiter, 안전은 SafetySupervisor, 하드웨어 출력은 제어 스레드가 단독으로 맡습니다.
   - 따라서 미션 하나를 수정해도 다른 미션이나 플랫폼은 수정하지 않아도 됩니다.
3. 안전검사는 계획기와 분리된 50 Hz 제어 스레드에서 수행합니다.
   - 판정 기준: 최신 스캔 + 현재 자세 + 확정 경로 + 실제 추종 법칙 rollout
   - LiDAR 유효시간 0.30 s는 Run78A와 같고, 완화하지 않았습니다.
   - 설정을 0.30 s 초과로 바꾸면 노드가 기동을 거부합니다.
4. 횡단보도 정지는 정지선을 odo 좌표로 고정하고 연속 감속 프로파일을 적용했습니다.
   - [합성] 앞범퍼–정지선 간격 평균 5.07 cm, 다중 제동 0회
   - 실제 오차는 `stop_coast_m`(밀림 거리) 실측값에 좌우되므로 실차 보정이 필요합니다.
5. 장애물 회피는 lattice를 통과공간(free-corridor) 동적계획으로 교체했습니다.
   - [합성] 회피 단독 7종 + 통합 4종 무충돌, 차로 정렬 ±5 cm
6. 이번 단계에서 결함 3건을 발견해 수정했습니다(§8.3).
   - 갈림길 종료 판정 누락: 이후 미션이 연쇄로 실패
   - 라바콘 미션 진입 불가
   - 미확정 점유물 앞 반복 제동
7. **실차 검증은 하지 않았습니다.**
   - Jetson에서의 빌드·실행, TensorRT 추론, 카메라·LiDAR·PWM 동작은 모두 [미검증]입니다(§9).
   - 실측하지 않은 성능 향상률은 제시하지 않습니다(§7).

---

## 1. 실행 구조

### 1.1 프로세스·스레드

| 프로세스 | 언어 | 스레드 / 주기 | 역할 |
|---|---|---|---|
| rplidar_node | C++ (기존) | 10 Hz | /scan |
| tt02_hw/hw_driver_node | C++ (Run75 재사용) | 50 Hz | PCA9685 PWM, 엔코더, `/vehicle/motion71`, 명령 워치독 0.3 s |
| tt02_perception/perception_node | C++ | 캡처 / 추론요청 / 후처리 3스레드 | V4L2 MJPG 수신 → BEV → YOLO 워커(shm) → 마스크·차선·정지선·V자 → `/run80/lane`, `/run80/signs` |
| tt02_yolo_worker.py | Python | 단일 | Ultralytics + TensorRT 엔진 추론 전용 (차선 우선, 표지판 ≤10 Hz) |
| tt02_drive/drive_node | C++ | 입력 / 계획 20 Hz / 조향 30 Hz / 제어 50 Hz (콜백그룹 분리, MultiThreadedExecutor) | DriveCore: 미션·경로·중재·안전·속도·조향 |
| tt02_recorder/recorder_node | C++ | 콜백 + 쓰기 스레드 | 비동기 CSV·JPEG 기록 (큐 상한, 실시간 경로와 분리) |

- 실행과 출발을 분리했습니다.
  - `run80`은 시스템 실행만 합니다.
  - `/run80/start` 호출 전까지 drive_node는 스로틀 1500 us(중립)와 조향 1730 us(중앙)만 발행합니다.

### 1.2 데이터 흐름 (typed 메시지, JSON 제거)

```
카메라 ─▶ perception_node ─(LaneObservation, SignDetections: 촬영 시각·촬영 시각 자세 포함)─▶ drive_node
LiDAR ─(/scan)─▶ drive_node (스캔 시각 자세로 world 고정 → 현재 자세로 재투영)
hw ─(/vehicle/motion71 50 Hz)─▶ drive_node(PoseHistory) / perception_node(PoseHistory)
drive_node ─(/cmd/steer_us, /cmd/throttle_us)─▶ hw
drive_node ─(DriveState 20 Hz, ControlState 50 Hz)─▶ recorder
```

- Run78A의 `/lane/control_bundle`(JSON 약 15 KB)과 `/lane/road_bundle`(JSON 약 19 KB)는 폐기했습니다.
- 대체 메시지: `tt02_msgs/LaneObservation`, `SignDetections`, `DriveState`, `ControlState`
- 계획·안전·제어는 한 프로세스 안에서 데이터를 직접 공유합니다. 스냅샷 복사 후 잠금을 해제하므로 직렬화하지 않습니다.

### 1.3 DriveCore 주기별 처리 (`tt02_core/drive_core.*`)

| 주기 | 처리 | 계획 지연 영향 |
|---|---|---|
| 계획 20 Hz | 입력 스냅샷 → 코너 추적 → 도로 모델 → 라바콘 추적 → 갈림길 종료 판정 → 미션 → 경로 생성 → PathArbiter | — |
| 조향 30 Hz | 확정 경로를 **현재 자세**로 재추종 (FF+FB `geometric_track`, 가변 lookahead) → 서보 응답 모델 → us | 받지 않음 (계획 시점 곡률 미사용) |
| 제어 50 Hz | SafetySupervisor → 경로상 점유물 연속감속 정지 → 곡률 속도상한 → SpeedPlanner → 속도 PI | 받지 않음. 계획 0.5 s 무응답 시 정지 |

### 1.4 PathArbiter 규칙 (단일 경로 출처)

1. 새 후보는 전방 길이 0.40 m 이상일 때만 승인하고, 승인 전에는 기존 유효 경로를 삭제하지 않습니다.
2. 차선 프레임이 거부되면 직전 정상 경로를 0.45 m / 1.2 s까지 유지합니다(Run78A `lane_hold_m/s` 동일).
3. 코너 원호는 blind 예산(남은 원호 + 0.22 m) 안에서 유지합니다. 안쪽선을 잃어도 바깥선으로 전환하지 않습니다.
4. 회피·라바콘 경로는 신규 계획이 실패해도, 기존 경로를 최신 스캔으로 재검증해 통과하면 유지합니다.
5. 유효 경로가 없으면 속도 상한을 0으로 두고 정지합니다(`path_lost`).
6. (R2-C) 같은 미션·같은 출처·비원호이고 직전 승인 후 .55 s·.18 m 이내면 연속 처리합니다.
   - 근거리 공통구간 차 ≤ .015 m: 기존 경로를 최신 스캔으로 재검증해 유지(`equivalent_kept`).
   - .025~.12 m이고 곡률 점프 ≥ .10 1/m: G2 연결 후보를 미션 verify 통과 + 개선 ≥ .05일 때만 채택(`g2_bridge`). 그 외 새 후보 승인.
   - 결정은 DriveState `path_arbiter`, drive.csv 열로 기록합니다. 기준값 3개는 [가정].
7. (R3) 신규 경로(원호 제외)는 미션 verify와 추종 가능성 검사(조향 rollout 1.0 m, 이탈 증가 ≤ .15 m [가정])를 모두 통과해야 승인합니다.
   - 실패 시 기존 경로를 keep + verify로 재확인해 통과하면 유지(`new_rejected_kept`), 아니면 정지(`new_rejected_stop`).
8. (R3) G2 후보가 모두 실패하면 기존 경로 전방 ≥ .40 m이고 verify 통과 시 유지(`g2_fail_kept`), 아니면 7번 검사로 신규 경로를 승인하거나 정지합니다.
9. (R3) 회피 미션은 기존 경로를 최신 스캔·차선으로 검증해 재계획 사유가 없으면 신규 계획 없이 유지합니다(`kept`).
   - 즉시 재계획: 기존 경로 충돌(unsafe), 최소 여유 < .10 m
   - 지연 재계획: 남은 길이 < 1.4 m, 도로 경계 위반 또는 경로 끝 횡차 > .12 m가 새 차선 프레임에서 2회 연속 (차선 잡음 1프레임은 무시)

### 1.5 안전 정지 조건 (SafetySupervisor, 제어 스레드)

| 조건 | 판정 | 동작 |
|---|---|---|
| 차량 상태 불명 | motion71 무효 또는 나이 > 0.15 s | 정지 |
| 센서 단절 | 최신 스캔 나이 > 0.30 s (Run78A 동일) | 정지 |
| 계획기 정지 | 계획 갱신 > 0.50 s | 정지 |
| 경로 소실 | 확정 경로 없음 또는 경로 끝 | 정지 |
| 충돌 위험 | 확정 경로·현재 곡률로 실제 추종 법칙 rollout → 차체(앞 0.31 / 뒤 0.08 / 반폭 0.09 m) + 여유 0.05 m 침범 거리 | 정지거리 내면 즉시 제동, 아니면 허용속도 제한 |
| 경로상 점유물 (Run80 추가) | 위 침범 거리를 정지 목표로 환산 | 정지선과 같은 연속 감속으로 점유물 앞 0.15 m 정지 [가정값] |

---

## 2. 공통 플랫폼과 미션 인터페이스

```cpp
struct MissionPlan {            // 미션 → 플랫폼 (유일한 출력)
  PathRequest path;             // None/Lane/Avoid/Cones/Branch/Parking
  double v_cap;                 // 미션 속도 상한
  StopTarget stop;              // 정지 목표: 후륜축 odo, 접근 상한, 정지 유지
  bool hold_brake; int branch_side; int steer_override_us;  // (주차 개루프 단계만)
};
struct MissionInput { ... }     // 플랫폼 → 미션: 검출(촬영 시각 좌표), 정지선 odo, V자, 차로 점유, 회피/라바콘/갈림길 상태
```

- 미션은 PWM 출력, 안전검사, 경로 확정을 하지 않습니다. 안전 상한은 미션과 무관하게 항상 마지막에 적용됩니다.
- 미션 순서와 중복 인식 방지는 Run78A 규칙을 그대로 이식했습니다.
  - Debouncer: 최근 3프레임 중 2회 확인, 클래스별 신뢰도
  - 정지 후 재인식 금지거리: 1.5 m
  - 갈림길 재반응 금지: 3.0 m
  - 서행 해제 후 재반응 금지: 1.0 m
- 표지판 1개 누락 시 연쇄 실패 검토
  - **A/B 표지판 누락 (R2-D 변경)**: 기본 방향 없음. V자 확정 후 방향 미확인이면 감속(.15 m/s [가정]) → 앞범퍼가 꼭짓점 .60 m [가정] 앞에서 정지 유지 → 표지판 재탐색, 확인되면 진입. 운용자 stop/start 가능.
  - **서행 표지판 누락**: 해당 구간만 서행하지 않고, 이후 미션에는 영향이 없습니다.
  - **카메라 cone 누락**: 라바콘에 진입하지 않고, 경로상 점유물 앞에서 연속 감속 정지합니다. [합성] 무충돌, 제동 1회
  - **갈림길 종료 누락**: Run80 1차 코드에서 연쇄 실패를 발견해 수정했습니다(§8.3).
- 미션 수정 위치 (R2-B 이후)
  - 인터페이스: `mission_api.hpp` (PathMission: perceive/observe/trigger/enter/update/propose/verify/blend_ok/keep/finalize)
  - 미션 클래스: `missions.hpp`, `mission_paths.cpp`(LaneFollow/Obstacle/Cones/Branch/Parking/Done), `mission_speed.cpp`(SlowZone/StopLine)
  - 진입·우선순위·공유: `mission_manager.cpp` (MissionBoard). 미션 전용 인식: `cone.cpp`, `avoid.cpp`, `fork.cpp`
  - 공통부(안전·중재·제어, `drive_core.cpp`, `path_arbiter.cpp`, `safety.cpp`)는 수정하지 않아도 됩니다.

---

## 3. C++ 전환 범위 (런타임 호출 경로 기준)

| 구성요소 | Run78A | Run80 | 위치 |
|---|---|---|---|
| 카메라 수신 | usb_cam(C++) → DDS 2.7 MB/frame | perception_node 내부 V4L2 MJPG (프로세스 간 전송 없음) | tt02_perception |
| BEV 투영 | Python(cv2) | C++ (원본 npz 값 그대로, 맵 차이 0 px) | tt02_core/bev |
| YOLO 차선·표지판 추론 | Python(Ultralytics, 노드 내부) | **Python 워커 유지** (같은 엔진, 같은 predict 인자) | tt02_yolo_worker.py |
| 마스크 후처리·차선 추출·점선·지그재그·정지선 | Python | C++ | tt02_core/lane_extractor, lane_geom |
| V자(갈림) 검출 | Python | C++ (원본 대조 40/40 일치) | tt02_core/bev(find_fork) |
| 센서 동기화·PoseHistory | Python | C++ (촬영·스캔 시각 보간, 외삽 금지) | pose_history.hpp |
| LocalRoadModel·코너 추적 | Python | C++ | corner, drive_core |
| 장애물(LiDAR)·회피 | Python(obstacle_gap, lattice) | C++ (통과공간 DP) | avoid |
| 라바콘 | Python(cone_logic, route57) | C++ | cone |
| PathArbiter | Python(여러 경로 출처) | C++ 단일 | drive_core |
| 미션 상태머신 | Python 1289줄 | C++ | mission |
| 안전검사 | Python + ctypes | C++ 독립 스레드 | safety |
| 속도 계획·PI, 조향 | C++(별도 노드) | C++ (동일 법칙, 한 프로세스) | speed_planner, speed_control, tracking |
| 기록 | Python(telemetry) | C++ 비동기 | tt02_recorder |
| launch | Python | Python (기동 시 1회, 실시간 아님) | tt02_bringup |
| 오프라인 도구 | Python | Python (허용) | tools/ |

- 런타임 Python 의존성 검사는 설치 스크립트 6단계에서 자동으로 수행합니다.
  - 설치본 `lib/tt02_*` 실행파일 중 스크립트가 `tt02_yolo_worker.py` 하나가 아니면 설치를 실패 처리합니다.
  - [합성] 소스 기준 확인 완료. 설치본 확인은 [미검증] (Jetson 미실행)

---

## 4. 제거·통합·교체 알고리즘

| 구분 | Run78A | Run80 | 근거 |
|---|---|---|---|
| 교체 | lattice 지역계획(local58, 차로 목표 고정 후보 65개) | 통과공간 (s,d) 동적계획 + 실제 추종 rollout 검증. (R3.1j) DP 형상 제한 기울기 .8·곡률 단계 3, 최적 경로가 검증 충돌로 탈락 시 DP 차체 앞·뒤 .15 m 연장 재탐색 1회(대체 후보), 진입 확인 = 기본 경로 또는 차로 통로(2.0 m, 코너 원호 중 제외), 계획 불가 시 자유거리 .8 m 에서 접근 중단 | 차로 고정 목표 때문에 장애물 사이 틈을 쓰지 못하고, 재생성 진동 발생 (ANALYSIS §6) |
| 교체 | 계획 시점 scan age로 주행 허가 | 제어 스레드에서 최신 스캔·현재 자세로 재검증 | 횡단보도 반복 제동 8회 중 5회의 원인 (ANALYSIS §4) |
| 교체 | 정지거리 계획 주기 샘플-홀드, 계단형 정지 프로파일(감속 0.8) | 정지선 odo 고정 + 제어 주기 남은거리 + 단조감소 연속 프로파일(0.3 [가정]) + 지수평균(0.35 [가정]) | 횡단보도 움찔거림 (ANALYSIS §5) |
| 추가 | 미확정 점유물 앞: 0.25 m/s 접근 → 안전 급정지 | 경로 rollout 침범 거리를 정지 목표로 환산, 연속 감속 | [합성] 제동 10회 → 1회 |
| 통합 | 경로 출처 다중(lane/corner/hold/branch/cone/avoid 각 노드) | PathArbiter 단일 | 신규 승인 전 기존 경로 삭제 방지 |
| 통합 | perception74 + obstacle_gap + mission_manager + speed/pure_pursuit (5개 프로세스) | perception_node + drive_node | JSON 직렬화·DDS 복사 제거 |
| 통합 | overlay 5단(run73~78) + `TT02_CORE_LIB` 환경변수 | 단일 워크스페이스 `~/tt02_run80_ws` | 실행 경로 추적 곤란 해소 |
| 제거 | JSON 번들 2종 | typed 메시지 | — |
| 제거 | ctypes C++ 호출 | 직접 링크 | — |
| 제거 | Python telemetry 영상 기록(lane.avi) | 원본 JPEG 5 Hz만 기록 | CPU 부하 |
| 유지 | 코너 안쪽선 우선, 원호 유지, 연속 곡률, FF+FB 조향, 가변 lookahead, 운동학 한계 | 이식 (§6) | 보존 요구 |
| 단순화 | 갈림길 주행·합류 판정(branch48/66/68, 역V 합류) | (R3.1e) A 왼쪽 / B 오른쪽 외곽 노란선을 진입부터 추적(위치·방향·연속성)해 안쪽 26 cm offset 경로. 종료 = 역 V 관측 이력 + 역 V 미관측 + 정상 차선쌍(exit_pair_evidence) + 중앙 경로 연결·충돌 검사 통과를 0.5 s 동시 유지 [가정]. 거리 상한 종료 없음(외곽선 유실 시 기존 경로 유지·안전 기능). BRANCH 중 코너 추적 미누적 (R3.1f) 종료 차선쌍은 BEV 전체 전방 차선쌍(exit_pair_evidence near=false), (R3.1i) 종료(합류) 단계는 차선 후보(LaneFollow, 코너 추적 시작) 연결 경로를 추종하고, 현재 경로와 차선 후보가 같은 통로(overlap_min·corridor_tol)이면 차선 후보를 인계 경로로 제출해 PathArbiter 승인 후 LANE 전환. 외곽선 추적 = 직전 형상과의 겹침 구간 위치·국부 방향·연결성 | 실차 기록 023723·003813·035611 재생. 합류 후 복귀는 실차 미확인 |
| 단순화 | 라바콘 완료(continuous58 차선 연결) | 통과 ≥1 + 전방 확정 콘 없음 0.5 m + 차선 관측 | 로그 없음 |
| 미이식 | multi74 점선쌍 fork 취소 | — | §9 미완료 |
| 슬롯만 | 카메라-LiDAR 장애물 군집 일치(`obstacle_match`) | YOLO obstacle 확인으로 대체 (원본 `obstacle_need_yolo: true`와 동작 동일) | — |

---

## 5. 문제별 대응 근거 (요구 4~6항)

### 5.1 횡단보도 움찔거림 (Codex 분석 직접 검증)

- [기록] 원인은 계획에 묶인 scan age가 300 ms를 넘은 것이었습니다.
  - 해당 시점에 `permission()`이 거부되어 제동 8회가 발생했고, 그중 5회가 횡단보도 구간이었습니다.
  - Codex 결과(19건 중 18건 허가 / 1건 정지)를 Run80 SafetySupervisor로 재현했고, 결과가 일치했습니다. 정지 1건은 최신 스캔도 306 ms로 만료된 경우입니다.
- 횡단보도에서만 심해진 이유
  1. 저속 구간에서 미션 tick 지터 증가 (P95 150.8 ms, 일반 구간 74.4 ms)
  2. 정지선 검출 Python 부하
  3. 계단형 정지 프로파일
- Run80 대응
  - LiDAR 유효시간은 그대로 0.30 s입니다.
  - 안전 판정을 계획 주기에서 분리했습니다.
  - 정지선을 촬영 시각 odo로 고정했습니다.
  - 남은거리를 50 Hz로 갱신하고, 단조감소 프로파일과 도달 후 1회 제동을 적용했습니다.
  - 저속 PI는 Run78A 이득을 유지했습니다. min_target 0.03 m/s 미만이면 중립입니다.

### 5.2 장애물 회피

- 입력: LiDAR 점(스캔 시각 자세로 world 고정)과 YOLO obstacle 확인을 함께 씁니다.
- 경로 생성
  - 다중 장애물 사이 실제 틈을 통과하도록 계획합니다.
  - 곡률 ≤ 0.75 1/m, 기울기 ≤ 0.5, 기울기 변화를 제한합니다.
  - 종단 2구간 기울기를 0으로 두어 평행 정렬합니다.
  - 이전 경로를 비용에 넣어 재생성 진동을 막습니다.
- 경로 검증: 실제 추종 법칙 rollout으로 검증하고, 통과 경로가 없으면 정지합니다.

### 5.3 차선·경로 성능 (요구 4항)

- GPU 경합 제거: 추론 프로세스를 1개로 두고, 차선 요청을 우선합니다. 표지판은 10 Hz 이하로 제한합니다.
- 최신 프레임 우선: 캡처 버퍼 1, 대기 프레임은 최신 것으로 덮어씁니다.
- shm 공유 버퍼: 이미지와 마스크를 복사 1회로 전달합니다.
- Jetson에서의 발행 간격·지연은 [미검증]입니다(§7).

---

## 6. 보존 항목 확인

| 항목 | 방법 | 확인 |
|---|---|---|
| 코너 안쪽선 우선(인코스) | CornerTracker 이식 (fit_inner_arc, inner offset 0.25) | [합성] 12케이스 반경오차 ≤0.05 m |
| 안쪽선 유실 시 원호 유지, 바깥선 전환 금지 | blind 예산 + `outer_fallback=false` 규칙 | [합성] 안쪽선 가림 코너 이탈 0, 횡오차 max 0.091 m |
| 재발견 시 자연 복귀 | 법선 ±0.025 보정, 2프레임 refit | [합성] |
| 연속 곡률, FF+FB, 가변 lookahead, 운동학 한계 | tracking.cpp(Run73) 원본 법칙·게인 그대로 | 이식 원본 대조 |
| YOLO 모델·엔진 | `lane_v2.engine`, `sign_best_v5.engine` 원본 복사 (sha256 대조), 같은 conf·imgsz | 설치 스크립트 [합성 1~4단계] |
| BEV 캘리브레이션 | npz → yml 변환 후 역검증 (값 일치), C++ 맵 차이 0 px | [기록·합성] |
| 5 cm 정지 여유 | `crosswalk_margin 0.05` 유지 | [합성] 평균 5.07 cm |
| 안전 정지 | §1.5 | [합성] 이상상황 5종 |
| 정상 동작 미션 | 순서·중복 방지 규칙 이식 | 갈림길·라바콘·주차는 [합성] 흐름만 확인 |

---

## 7. 성능 전후 비교

| 항목 | Run78A [기록, Jetson] | Run80 |
|---|---|---|
| 차선 발행 간격 (ms) | 중앙 113.8 / P95 222 / P99 324 / 최대 615 (≈8.8 Hz) | **미측정** (목표 15~20 Hz) |
| 촬영→차선 발행 (ms) | 중앙 157.6 / P95 233.7 | **미측정** |
| 미션 tick 간격 (ms) | 중앙 50 / P95 66.6 / P99 127.5 / 최대 307.6 | **미측정** (계획 20 Hz 독립 타이머) |
| 제어기 측 scan age (ms) | 중앙 187.9 / P95 248.6 / 최대 409.8 | 구조상 최신 스캔 사용. 수치 **미측정** |
| 조향 시 차선 참조 나이 (ms) | 중앙 275 / P95 1931 | **미측정** |
| 계획 1회 처리시간 | — | [합성, x86] 시나리오별 중앙 0.32~4.30 / P95 ≤5.69 / 최대 9.83 ms (결과 파일 기준. 실행마다 변동, 다른 실행에서 최대 18.8 ms 관측). Jetson 값 아님 |
| 회피 계획 1회 | — | [합성, x86] P95 4~7 ms |

- Run80 Jetson 수치는 측정하지 않았으므로, 향상률을 제시하지 않습니다.
- 첫 실차 주행 후 `log80` 기록에서 다음 열로 같은 지표를 산출할 수 있습니다.
  - `lane.csv`: total_ms, capture_age_ms
  - `drive.csv`: plan_ms
  - `control.csv`: control_ms, scan_age

---

## 8. 검증 결과

### 8.1 12단계

| # | 단계 | 결과 | 구분 |
|---|---|---|---|
| 1 | 소스·실행구조 분석 | 완료 (ANALYSIS_Run78A §1) | 기록 |
| 2 | 수정 전 성능·실패원인 | 완료 (§2~6) | 기록 |
| 3 | 설계·코드 | 완료 (tt02_core + ROS 패키지 6종) | — |
| 4 | 컴파일·단위시험 | 코어 4종 PASS (x86 g++). ROS 노드는 모의 헤더 타입검사만 통과 | 합성 / ROS 빌드 미검증 |
| 5 | 회귀 | 차선 추출 122프레임, BEV 맵 0 px, 투영 4.99e-10 m, V자 40/40 일치 | 합성(원본 코드 대조) |
| 6 | 실패 로그 재현 | 안전검사 19건 → 18건 허가 / 1건 정지 (Codex와 일치) | 기록 |
| 7 | 횡단보도 | 200회: 간격 평균 5.07 cm (3.91~6.90), 다중제동 0, 재가속 0. 로그 근사 모델에서는 평균 7.16 cm | 합성 |
| 8 | 장애물 폐루프 | 회피 7종 + 통합 4종 무충돌, 정렬 ±5 cm. Run78A 실패시점 상태 통과 | 합성 |
| 9 | 정렬·연속성 | 코너·S자 이탈 0 (횡오차 max 0.103 m), 계획간 횡변화 P95 ≤0.023 m | 합성 |
| 10 | 센서 단절·충돌 정지 | 스캔·자세 단절, 차선 3 s 소실, 돌발 장애물 → 정지, 무충돌. 0.4 s 공백은 주행 유지 | 합성 |
| 11 | 런타임 Python 의존성 | 소스 기준 YOLO 워커 + launch만. 설치본 자동검사는 설치 스크립트에 포함 | 합성 / 설치본 미검증 |
| 12 | 통합 빌드·설치 | 설치 스크립트 1~4단계를 가짜 HOME에서 실행해 통과. 5단계 이후(colcon 등) 미실행 | 합성 / 미검증 |

### 8.2 DriveCore 폐루프 20종 [합성]

- 결과 원문: `docs/results/step7-10_drive_closed_loop.txt`
- 직선·코너(가림 포함)·S자, 회피 4종, 라바콘 3종(횡이동·곡선 통로·카메라 누락), 갈림길→장애물 연쇄, 횡단보도, 이상상황 5종: 전부 PASS
- 시뮬레이터는 실제 DriveCore 코드를 그대로 구동합니다. 다만 차량 종방향 모델(τ 0.49 s 등)과 센서는 가정 모델이며, 실차가 아닙니다.

### 8.3 이번 단계에서 발견·수정한 결함

| 결함 | 영향 | 수정 | 확인 |
|---|---|---|---|
| `branch_exit` 미설정 | 갈림길 후 BRANCH 고착 → 장애물·라바콘 미진입 (연쇄 실패) | §4 단순화 종료 판정 | 수정 전 FAIL / 수정 후 PASS |
| `cone_corridor` 미설정 | 라바콘 미션 진입 불가 | cone 모듈 이식 + 연결 | 라바콘 3종 PASS |
| 미확정 점유물 접근 시 안전 급정지 반복 | 제동 10회, 이격 0.078 m | 경로상 점유물 연속감속 정지 | 제동 1회, 이격 0.16 m |
| `SafetyResult.s_free` 기본값 0 | 경로 없음 상태를 충돌거리 0으로 오인할 수 있음 | rollout 수행 시(`path_ok`)에만 사용 | 전 시나리오 제동 원복 |
| `.gitignore`의 `install/`이 `tools/install` 차단 | 설치용 변환기 누락 | 예외 규칙 추가 | MANIFEST 포함 |

---

## 9. 완료 / 미완료 / 미검증

### 9.1 완료 (코드·합성 검증 기준)

- tt02_core 전 모듈
  - 차선, 코너, BEV, V자, 미션, 정지, 회피, 라바콘, 안전, 속도, 조향, DriveCore
- 단위·폐루프 시험
- ROS 패키지 소스 7종
  - tt02_core, tt02_msgs, tt02_hw, tt02_perception, tt02_drive, tt02_recorder, tt02_bringup
- 설치 스크립트, MANIFEST, BEV 변환·역검증
- 문서: 본 문서, ANALYSIS_Run78A, PROGRESS

### 9.2 미완료 (임의로 완료 처리하지 않음)

| 항목 | 상태 | 영향 |
|---|---|---|
| multi74 점선쌍 fork 취소 | R2-D 이식 완료 (`dash_pair`) [합성] | 실제 점선 인식 잡음 하 동작은 [미검증] |
| 갈림길 합류 정밀 판정 | 시야 기반 (R3.1e) | 섬 끝이 BEV 근거리(약 .45~.7 m) 안으로 들어간 뒤 정상 차선쌍이 보이면 복귀 (섬 끝 통과 거리 미계산). 외곽선을 계속 놓치면 BRANCH 유지 + 기존 경로 유지·path_lost 안전 처리 |
| 라바콘 완료의 차선 연결 | 단순화 | 콘 구간 출구에서 차선 재획득 경로는 실차 확인 필요 |
| 주차 동작 | `parking_steps_flat: [0.0]` (Run78A도 미작성) | 주차 표지판 인식 시 DONE으로 정지 |
| 카메라-LiDAR 장애물 군집 일치 | R2-D 이식 완료 (`obstacle_match`) [합성] | 카메라 외부 파라미터 오차 영향 [미검증] |
| 차선 잡음 하 회피경로 재승인 증가 | R3-6 수정 [합성] | noise_lane_single 승인 126 → 4, tv_k 3.31 → 1.34. 실차 로그로 확인 필요 |
| 자기차체 외곽·부착물 실측 | 미완료 | rear_m [가정], self_boxes 비움. `self_filter_check.py`로 실차 기록 확인 후 기입 |
| 주차 | 미작성 (Run78A 동일) | 위 행 참조 |

### 9.3 미검증 (이 환경에서 확인 불가)

- ROS2 Jazzy colcon 빌드·노드 기동, QoS, MultiThreadedExecutor 동작
- CUDA·TensorRT 엔진 로드와 추론 시간, YOLO 워커 shm IPC
- 카메라 색 처리 차이: usb_cam `mjpeg2rgb` vs OpenCV MJPG `imdecode`
  - 디코더가 달라 화소 단위 차이가 있을 수 있습니다. YOLO 검출에 주는 영향은 확인하지 못했습니다.
- RPLIDAR, PCA9685, 엔코더 실동작 / Jetson CPU·GPU 부하와 §7 지표
- 실차 파라미터 [가정·실측 필요]
  - `stop_coast_m` 0.03, `stop_profile_decel` 0.3, `safety_latency` 0.15 s
  - `brake_us` 1350, `ff_offset_us` 1590, `obstacle_stop_gap` 0.15
  - (R3.1f) 파라미터 추가 없음. 갈림길 종료 차선쌍의 시작점(.85 m)·차량 위치(.23 m) 조건은 코너 출구에만 적용
  - (R3.1g) 장애물 미션 진입·종료·확인 전 감속 = 카메라 obstacle 매칭 LiDAR 군집 기억(world) 기준 lane_blocked/path_blocked. 기억 관리 상수(중복 .02 m, 차량 뒤 1.0 m 삭제)는 판정 범위 밖
  - (R3.1h) 주행 판단 = 기본 경로(현재 확정 경로) 실제 추종 rollout 차체 영역 검사 1회/주기 (MissionBoard.base_poses). R3.1g 의 lane_blocked(진입)·path_blocked(원호)·target_blocked·정렬 종료 대체.
    ObstacleMission = 공통 계획 모드: 진입 = 카메라 확인 대상이 기본 경로와 충돌(A안) 또는 A/B 목표 쪽 차로 존재(카메라 무관), 진입 시점 계획 가능할 때만.
    복귀 = 차선 후보 blocked_ahead rollout + 후보 기하 차체 영역 비충돌(LiDAR + 대상 기억 + 섬) + 길이 >= track_check_m + 목표 적합 + PathArbiter 선택.
    CorridorPlanner 목표: RoadFrame.goal(목표 방향 가장 바깥 관측 차로) 종단 비용 w_goal, 섬 기억 있으면 goal_hard(목표 영역 밖 종단 금지), goal_state 로 도달 불가 구분.
    섬 경계 기억(BranchMission, world): V 확정 시 V 쌍 다리 + BRANCH 중 안쪽 노란 다리, 같은 선 이전 관측 교체(.10 m [가정]). 검증에서는 도로 경계와 같은 허용(차체 외곽 edge_margin+.01), 계획(DP)에서는 물체 여유. SafetySupervisor 미사용.
    A/B = 표지판 검출 거리 창(.5 m, 비 2.0, 최소 2.0 [가정]), BRANCH 중 고정.
  - (R3.1e) 갈림길 종료 동시 유지 0.5 s, 역 V 확정 3프레임, 외곽선 추적 게이트(.10 m / 20도), 섬 경계선 간격 상한 1.25 차로폭 (코드 상수 [가정]); branch_min_m/branch_max_m 삭제
  - (R2) `road_max_age` 1.2 s / `road_max_m` 1.0 m, `v_branch_search` 0.15, `branch_stop_gap` 0.60, `branch_veto_s/m` 0.65 s/0.35 m,
    `obstacle_match_conf` 0.30, `obstacle_link` 0.06, `arbiter_equiv_tol/age/m` 0.015/0.55/0.18, `arbiter_blend_dk/gain` 0.10/0.05, 스캔 유효 최소 광선 360·반사 100
- 시뮬레이터 잡음 수준(차선 점·강체 잡음, 자세 드리프트, 스캔 시각 오차)과 run78a_like 장애물 배치는 [가정]·[추정 배치]입니다.
- (R3) [가정] `scan_wait_max` .10 s, `motion_late_max` .50 s, `track_dev` .15 m, `track_check_m` 1.0 m, `keep_ahead` 1.4 m, `keep_clear` .10 m, `keep_end_tol` .12 m, `keep_noise_n` 2, `lidar_range_max_fallback` 6.0 m
- (R3) rplidar 드라이버의 실제 range_min/range_max 게시값, ROS2 실행기의 콜백 동시 실행 형태, hw_driver·PCA9685 실제 출력 순서
- (R3) 갈림길 합류 후 2차로 구간(경계 배치)은 시뮬레이터 합성 가정입니다.
- 설치 스크립트 전체 실행, `status80`·`start`·`stop` 실제 서비스 응답 (x86에서 모의 ros2로 문자열 처리만 확인)
- 곡선 도로 위 장애물, 실제 갈림길·라바콘 형상, 주차

---

## 10. 설치·실행

### 10.1 설치 절차

1. 저장소를 Jetson `~/lline-`에 둡니다.
2. VS Code에서 `tt02_run80_ws/install_run80.sh` 전체를 복사해 Jetson 터미널에 붙여넣습니다.
   - 또는 `bash ~/lline-/tt02_run80_ws/install_run80.sh`로 실행합니다.
3. 스크립트가 진행하는 단계
   1. 소스 검증
   2. 백업(`~/tt02_backup/run80_install_<시각>/`): 기존 Run78A 등 워크스페이스는 압축 사본만 만들고 변경하지 않습니다.
   3. 모델·BEV
   4. 코어 빌드·단위시험
   5. colcon 빌드
   6. 무결성·Python 의존성 검사
   7. 명령 등록
4. sudo와 모터 노드 실행은 하지 않습니다.

### 10.1a 증분 업데이트 (update_run80.sh, R3.1a부터)

- 최초 설치·복구는 `install_run80.sh`, 이후 버전 반영은 `update_run80.sh`를 씁니다.
  - `bash ~/lline-/tt02_run80_ws/update_run80.sh --check`: 변경 목록·빌드 계획만 표시
  - `bash ~/lline-/tt02_run80_ws/update_run80.sh`: 업데이트
  - `bash ~/lline-/tt02_run80_ws/update_run80.sh --rollback`: 가장 최근 성공 업데이트를 되돌림(반복 시 한 단계씩)
- 판단 기준은 새 소스의 `MANIFEST.sha256` 해시와 설치본 파일 해시의 차이입니다. 바뀐 파일만 백업·교체하고, 나머지 파일은 건드리지 않아 수정 시각이 유지됩니다.
- 유지: `build/`, `install/`, `build_core_check/`, `log/`, 컴파일 캐시, YOLO 엔진(`RUN80_MODEL_DIR`를 줄 때만 해시가 다르면 교체), BEV yml(변환기가 바뀌고 결과가 다를 때만 교체), 명령 파일(install_run80.sh의 명령 정의가 바뀔 때만 교체).
- 이전 워크스페이스(Run73~78)는 읽지도 백업하지도 않습니다. 백업은 `~/tt02_backup/run80_update_<시각>/`에 변경 파일과 빌드 대상 패키지의 설치본(엔진 제외)만 담으며, 최근 10개만 보관합니다.

| 변경 위치 | colcon 증분 빌드 | 코어 시험 | 새 실행파일 확인 |
|---|---|---|---|
| tt02_core src/include | core + hw, perception, drive (재링크) + bringup | 증분 빌드 + 단위시험 전체 | hw_driver, perception, drive |
| tt02_core test만 | 없음 | 증분 빌드 + 단위시험 전체 | 없음 |
| tt02_msgs | msgs + perception, drive, recorder + bringup | 안전 회귀(test_safety_core, test_drive) | perception, drive, recorder |
| 노드 소스(drive 등) | 해당 패키지 + bringup | 안전 회귀 | 해당 노드 |
| config·launch·YOLO 워커 | 해당 패키지 | 안전 회귀 | 설치본 파일 = 새 소스(cmp) |
| tools·문서성 파일만 | 없음 | 없음 | 없음 |

- 빌드 대상은 `colcon list --packages-above`(변경 패키지 + 이를 의존하는 패키지)로 정하고, colcon 인자는 install_run80.sh와 같게 둡니다(인자가 다르면 전체 재구성).
- 새 코드 검증: 빌드 산출물이 이번 업데이트 시작 이후 생성되었는지, 설치본이 빌드 산출물과 같은지, 해시가 이전과 달라졌는지(같으면 경고), libtt02_core.a 재설치·재링크 여부, ldd 누락, 변경 없는 파일의 수정 시각, 엔진 해시, 5개 명령 정의를 확인합니다.
- (R3.1b-u1) 실행파일 검증은 ELF Build ID 비교입니다(없으면 .text/.rodata/.data 해시). CMake 설치 시 RPATH_CHANGE/REMOVE 로 바이트가 달라지는 것은 정상으로 보고, 이전 설치본과 해시가 같은 노드(변경 코드를 쓰지 않음)도 허용합니다. 구버전 설치(Build ID 불일치)와 빌드 캐시 미반영(산출물이 바뀐 소스·정적 라이브러리보다 오래됨)은 실패 처리합니다. `update_run80.sh --selftest`로 실제 CMake ELF 빌드·설치 시험(11항목)을 돌릴 수 있습니다.
- 소스 교체·시험·빌드·검증 중 하나라도 실패하면 자동으로 소스·설치본·명령을 업데이트 전 상태로 되돌립니다. Run80 실행 중에는 업데이트를 거부합니다.

### 10.2 명령

| 명령 | 동작 |
|---|---|
| `run80` | 시스템 실행만 합니다(차량 정지 상태). 예: `run80 dry_run:=true` (hw가 I2C/GPIO를 열지 않음, start 거부) |
| `status80` | drive_state 1회 표시: `ready`(출발 가능 또는 거부 사유: motion/lidar/lane/yolo_sign_not_ready, dry_run), started, dry_run, 모드 |
| `start` (= `run80_start`) | `/run80/start`: 출발. 수락/거부와 사유 표시. stop 후 재출발 가능(이전 허가·계획 폐기, 최신 센서 확인) |
| `stop` (= `run80_stop`) | `/run80/stop`: 미션 종료 + 정지 유지. 응답이 없으면 run80 창에서 Ctrl+C → hw 워치독 0.3 s 후 중립 |
| `log80` | 최신 `~/tt02_logs/run80_*` 폴더를 tar.gz로 압축 (csv, scan, raw jpg, 실행 당시 run80.yaml 사본) |

- 모든 명령은 `ROS_DOMAIN_ID=77`로 실행합니다. 기존 `start`/`stop` alias는 해제 후 재정의하며, 다른 프로그램과 겹치면 `run80_start`/`run80_stop`을 씁니다.
- colcon 빌드는 `--base-paths src`로 워크스페이스 src만 탐색합니다.

### 10.3 실차 첫 시험 권장 순서

1. 바퀴를 띄운 상태에서 `run80 dry_run:=true`로 실행합니다. 확인 항목은 다음과 같습니다.
   - `ros2 topic hz /run80/lane`
   - `/scan`
   - `/run80/drive_state`
   - recorder 기록 생성
   - `status80`: `ready: dry_run` 표시, `start` 는 `거부: dry_run` 으로 응답해야 정상
2. 바퀴를 띄운 상태에서 `run80` → `status80`(ready 확인) → `start`
   - 조향 방향, 스로틀 중립, `stop` 응답을 확인합니다.
3. 바닥 저속 시험: `v_cruise`를 낮춥니다.
   - `src/tt02_bringup/config/run80.yaml`을 수정한 뒤 `colcon build --packages-select tt02_bringup`
4. 횡단보도 정지 반복 시험으로 `stop_coast_m`를 보정합니다.
   - 정지 간격 실측값 − 0.05 m만큼 조정
5. (R3) 자기차체 필터 확인: 저속 직진 주행 기록 후 `log80` 폴더에서
   `python3 -I ~/tt02_run80_ws/tools/analysis/self_filter_check.py scan.csv --motion motion.csv --control control.csv --yaml run80.yaml --out self_check.txt`
   - 외곽 밖 지속점이 나오면 해당 위치 부착물을 육안 확인한 뒤에만 `self_boxes` 또는 외곽 치수를 기입합니다. 산발 점이면 필터를 넓히지 않습니다.
   - 외곽 내부 점이 0에 가까우면 LiDAR 장착 위치·angle_offset을 먼저 확인합니다.
6. 장애물 → 라바콘 → 갈림길 순으로 단일 구간 시험을 합니다.
   - `start_state`로 구간 단독 시작이 가능합니다.

---

## 11. 소스 위치

| 경로 | 내용 |
|---|---|
| `tt02_run80_ws/src/tt02_core` | ROS 비의존 C++ 코어 + 시험(test/) |
| `tt02_run80_ws/src/tt02_{msgs,hw,perception,drive,recorder,bringup}` | ROS2 패키지 |
| `tt02_run80_ws/install_run80.sh`, `MANIFEST.sha256` | 설치 |
| `tools/` | 오프라인 분석·회귀·설치 변환 도구 (Python) |
| `docs/` | 본 문서, ANALYSIS_Run78A.md, PROGRESS.md, results/ |
