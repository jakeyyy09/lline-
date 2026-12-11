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
| B | 완료 | docs/results/R2_B_modules.txt |
| C | 완료 | docs/results/R2_C_g2_arbiter.txt |
| D | 완료 | docs/results/R2_D_branch.txt |
| E | 완료 | docs/results/R2_E_obstacle.txt (잡음 하 재승인 증가는 한계로 기록) |
| F | 완료 | docs/results/R2_F_install_logs.txt |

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

### B. 미션 독립 모듈화 (완료)
- 구조: `mission_api.hpp`(입력 프레임·DriveConfig·PlanContext·CueFilter·MissionBoard·PathMission 인터페이스·LocalRoad),
  `missions.hpp` + `mission_paths.cpp`(LaneFollow/Obstacle/Cones/Branch/Parking/Done), `mission_speed.cpp`(SlowZone/StopLine),
  `mission_manager.cpp`(LocalRoad·CueFilter·CorridorPath·MissionManager), `path_arbiter.hpp/cpp`(공통 PathArbiter).
- 인터페이스 1개(PathMission: perceive/observe/trigger/enter/update/propose/keep/finalize) + 미션 클래스. 플러그인 없음.
- 진입 규칙: 우선순위 > 활성 미션 잠금 수준 (주차 2 > 라바콘·갈림길·장애물 1; 잠금 LANE·갈림길대기 0, 라바콘 1, 장애물·갈림길진행 3).
- 미션 간 공유는 MissionBoard(cues, reason, cone_corridor, stop_pending)만. DriveCore 에서 미션별 분기 제거.
- 제거: MissionSequencer, MissionInput, fork_enable(미사용), t_stuck_(미사용), lane_good_world_/lane_arc_(미사용),
  test_avoid.cpp(시험 내부에 미션·계획기를 따로 조립한 중복 실행 경로) -> test_obstacle.cpp(DriveCore 경유).
- 의도적 차이(시험 수치 무영향 확인): 장애물·라바콘 미션 진입 시 회피 경로 상태 초기화(미션 간 결합 제거).
- 검증: test_drive 22종 수치 동일, test_crosswalk 200회 출력 동일, ctest 6/6, TSan 0건.

### C. 공통 G2 연결기 + PathArbiter (완료)
- 계측: 회피 중 조향명령 변화의 88%가 경로 재승인 직후 발생(single_center). 매 계획주기 재승인.
- g2_join(Run76 5차 Hermite + Run78A candidates/overlap/inside_observed 이식). PathArbiter: 같은 미션·출처·비원호·.55 s/.18 m 이내만 연속 처리,
  동등 후보(.015 m) 기존 경로 재검증 후 유지, 같은 통로(.025~.12 m)·조향 점프(>= .10) 시 G2 연결 후보를 미션 verify 통과 + 개선(>= .05)일 때만 채택.
- PathMission::verify / blend_ok 추가 (Lane: 관측 경계 .035 m, 일반 차선만 연결 / Corridor: CorridorPlanner::verify / Branch: 불허).
- CorridorPath 내부 경로 사본 제거 -> PlanContext.active 단일화. DriveState.path_arbiter, drive.csv 열 추가. yaml arbiter_* 5개.
- 결과: test_g2 수정 전 6 FAIL -> 0. 경로 승인 약 1/4~1/8, 조향 총변동 avoid_staggered 2.24 -> 1.61 /m, 코너 max_dk 0.34 -> 0.06, 전 시험 PASS.
- 한계: Run80 추종 법칙에서는 G2 연결 효과가 제한적(채택 드묾). 기준값 3개 [가정] — 실차 로그로 재조정.

### D. 갈림길 (완료)
- 실패 시험 test_branch 8종 수정 전 전부 FAIL -> 수정 후 9종 + 단위 11 PASS.
- fork.hpp(dash_pair/obstacle_scene/obstacle_match). BranchMission: 방향(A/B 표지판만) / V(연속 확인 + 거부 조건) 분리, 기본 방향 삭제,
  방향 미확인 시 감속 -> 꼭짓점 앞 .60 m 정지 -> 재탐색. 같은 꼭짓점 거부 유지. ObstacleMission 진입은 카메라-LiDAR 매칭 필수.
- 시뮬레이터 실제 분기·합류 형상. branch_then_obstacle 은 test_branch 로 이동.
- E 입력: 진입 1.6 m / 종료 1.4 m 불일치, 점선 미관측 시 vehicle_outside_corridor 정지.

### E. CorridorPlanner 추가 검증 (완료)
- test_obstacle 9종 추가(곡선·차선/자세 잡음·스캔 시각 오차·점선 미관측). 수정 전 8 FAIL -> 수정 후 16종 PASS.
- 진입/종료 판정 통일(LocalRoad.blocked), smooth_path 기준선 평활, 흰 점선 경계일 때 옆 차로 통로 생성.
- 한계: 차선 잡음 하 회피경로 재승인 약 3배. world 기준선 평활 시도했으나 악화되어 원복.
- F 입력: 설치 스크립트(ROS_DOMAIN_ID 77, alias 충돌, --base-paths src, dry_run·준비 표시), path_x/y, Replay·성능 로그, MANIFEST.

### F. 설치·로그·문서 (완료)
- install_run80.sh: --base-paths src, ROS_DOMAIN_ID=77, alias 해제 + run80_start/run80_stop, start/stop 사유 표시, status80, bashrc 충돌 경고.
- DriveState path_x/y 게시(lane_straight 수정 전 0 -> 386틱), drive.csv path 열, 실행 파라미터 사본 로그 보존.
- 문서: ARCHITECTURE_Run80.md R2 개정, Run80_결과보고서.docx 재생성(pandoc, 기존 양식 참조), MANIFEST 재생성.
- 남은 일: Jetson 설치·실차 검증 (사용자 측).
