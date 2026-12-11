# Run80 R2 (검토 반영) 진행 기록 — 중단 후 재개용

사용자 확정 사항 (2026-12-11):
- A~F 연속 진행, 중간 확인·중간 설치본 제공 없음. 최종 통합본 1회 제공.
- A 방향 자동 진입 비활성. 갈림길(V자) 판단과 A/B 방향 판단 분리. 표지판 누락 시 안전 범위 재탐색, 임의 A 선택 금지.
- stop 후 start 재출발 허용: 기존 허가·오래된 명령 초기화, 최신 센서·경로 안전 확인 후 출발.
- 순서: A(안전결함 1·2·3·8) → B(미션 모듈화) → C(G2 연결기·PathArbiter) → D(갈림길) → E(장애물) → F(설치·로그·문서).
- 보존: C++ 구조, 차선 생성기, CorridorPlanner, 횡단보도 개선. 불필요 알고리즘·중복 경로 제거, 예외처리 덧붙이기 지양.
- 각 결함: 실패 시험 먼저 추가 -> 수정 -> 통과 확인.

## 단계 상태
| 단계 | 상태 | 비고 |
|---|---|---|
| A | 완료 | docs/results/R2_A_safety.txt |
| B | 대기 | |
| C | 대기 | |
| D | 대기 | |
| E | 대기 | |
| F | 대기 | |

## 작업 로그

### A. 안전 결함 (완료)
- 실패 시험 선추가: `test_safety_core.cpp`(24항목, 수정 전 13 FAIL), `test_threads.cpp`(실스레드 스트레스, 수정 전 TSan 경고 2건·재출발 불가),
  `test_drive` 신규 `fault_scan_no_returns`, `avoid_lane_lost`(수정 전 유효조건 없을 때 차선 소실 후 2.93 m 진행 -> 수정 후 0.21 m).
- 수정 내용
  - free_distance: 시작 자세 차체 내부 점 -> s_free 0(정지). 여유 안쪽 점은 '지금보다 가까워지면' 침범(허용 1 mm, 기존 1 cm), 전방 예외 조건 제거.
  - 자기차체 필터: 앞범퍼 앞(x > front) 점은 제거 안 함 (Run78A drop_self_points 규칙 복원, run6 사례). 부착물은 self_boxes.
  - 스캔 유효성: ScanFrame n_beams/n_valid. SafetySupervisor `scan_invalid` (광선 < 360 또는 반사 < 100; Run78A 기록 최소 720/554).
  - 입력 순서: on_scan/lane/signs/motion 시각 역행·중복 거부. 스캔 시각 자세 결합을 DriveCore 로 이동(노드 PoseHistory 중복 제거):
    자세 미도착이면 대기, 다음 자세 도착 시 보간 결합, 외삽 없음, 직전 정상 스캔 유지. 0.30 s 만료 기준 그대로.
  - 도로 모델 유효시간 1.2 s·거리 1.0 m [가정] 을 모든 미션에 적용 (초과 시 회피 경로 생성·재검증 중단 -> road_stale 정지).
  - 주행 허가: MissionSequencer started_/start/force_done 제거(중복 경로). DriveCore 가 armed + 세대(gen) 관리(out_mu_ 보호).
    start(now): 자세·스캔(유효)·차선·YOLO 표지판 최신성 + 외부 차단(dry_run) 확인, 거부 사유 반환. stop: 허가 해제 + 세대 증가.
    plan 게시 시 세대 불일치면 폐기. 재출발: 미션·경로 유지 허가·속도계획·PI 초기화, 새 세대 첫 계획 전 중립. stop 후 PI 유지(제동 펄스).
    start_state 가 WAIT_START 가 아니어도 start 전 출발 금지(수정 전 1510 us 출력 재현).
  - last_k_cmd_ atomic, 조향·제어 스레드가 허가/세대 스냅샷을 같은 잠금에서 읽음.
  - 주차: 개루프 단계도 SafetySupervisor 고정조향 rollout(전·후진) 검사. SpeedPlanner 후진은 min(요청, 안전허용), 제동·만료 시 0. 기존 우회 2곳 삭제.
  - perception: 차선 클래스명을 추론 스레드에서 작업에 복사 (재연결 중 후처리 스레드와 공유 제거).
  - drive_node: start 응답에 사유, dry_run 파라미터(launch 전달) -> 출발 거부. DriveState ready/dry_run 게시, recorder drive.csv 기록.
- 검증: ctest 6/6, test_safety_core 0 FAIL, test_drive 22종 PASS(기존 20종 수치 동일), TSan 0건(수정 전 2건), 기록 재현 18/1 불변,
  모의 헤더 노드 컴파일 경고 0, 파라미터 대조 불일치 0.
- 미검증: ROS2 MultiThreadedExecutor 실제 동작, Jetson 스케줄링, 실차 제동 펄스, 다른 주행장 스캔 반사 수.
