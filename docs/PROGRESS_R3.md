# Run80 R3 (독립 검토 결함 1~7 수정) 진행 기록 — 중단 후 재개용

사용자 확정 (2026-12-11): 1~7 수정 방향 전체 동의, 중간 확인 없이 연속 진행, 최종 R3 통합본 1회 제공.
- b4d5500(WIP) 검토 후 활용/교체. 최종본에서 모든 결함 시험 통과.
- 주의: (1) 자기차체 필터는 과거 741프레임 결과를 현재 차량에 단정하지 말 것 -> 차체 주변 원본·필터 결과 기록
  (2) stop 과 PWM 계산·게시 동기화, 긴 잠금 금지. 노드 게시 순서 보장과 하드웨어 출력 순서 보장 구분
  (3) 기존 경로 우선 유지: 차선 잡음으로 경계/끝 정렬 조건 반복 붕괴 금지, 실제 장애물·충돌 위험 시 재계획·정지 지연 금지
  (4) G2 실패 + 기존 경로 무효: 신규 경로 안전성·추종 가능성·조향 전환 검증 후 승인, 없으면 정지
  (5) CorridorPlanner, 차선 생성, 코너 안쪽선, 횡단보도, C++ 아키텍처 유지 (6) 추가 리팩터링·알고리즘 교체 금지
- 실행 방식 유지: run80 / start / stop / status80 / log80. MANIFEST·설치 스크립트 갱신.

## 단계 상태
| 항목 | 상태 | 비고 |
|---|---|---|
| 1 free_distance | 완료 | |
| 2 자기차체 필터 | 완료 | 확인 도구 tools/analysis/self_filter_check.py. self_boxes·rear_m 실측은 미완료 |
| 3 LiDAR 유효성 | 완료 | |
| 4 자세 동기화 | 완료 | |
| 5 stop-PWM 게시 | 완료 | |
| 6 재계획·Arbiter | 완료 | test_keep 6 FAIL → 0, test_g2 기대값 갱신 |
| 7 공통 설정·시험·기록 | 완료 | branch_then_obstacle_pass, popup_on_kept_path |
| 최종 회귀·문서·MANIFEST·통합본 | 완료 | R3_final_regression.txt, R3_fixes.txt, Run80_R3_jetson.tar.gz |

## 작업 로그

### 1~5, 7(설정·기록) — 체크포인트
- 수정 전(6391abc) 실패: docs/results/R3_pre_safety_6391abc.txt (1~4번 9항목 중 7 FAIL), R3_pre_threads_6391abc.txt (stop 이후 >1500 게시 3~8건/4 s)
- 1: need >= 0, 모든 예측 자세 d<=0 충돌, 반환값 = 침범 직전 자세까지 거리(이산 rollout 1틱 보수)
- 2: in_self = 실제 외곽 내부만(self_tol 삭제), n_band 진단(외곽 밖 3 cm). self_boxes 빈 값 유지
- 3: LaserScan range_min/range_max 측정범위 밖(inf·NaN·1000 m)은 무효 n_out. 노드가 msg 범위값 전달(무효 시 lidar_range_max_fallback)
- 4: MotionState.rx(노드 수신 시각). 역행 stamp: rx 도 크게 과거 + stamp≈rx -> 시계 초기화(이력·입력 전부 초기화, 허가 해제), 그 외 폐기.
     이력 삽입은 순서 검사 후. 스캔 자세 대기 상한 scan_wait_max .10 s [가정], 폐기 사유 누계(InputStats)
- 5: 계산은 잠금 밖, 게시만 cmd_mu_ 안에서 세대 확인 (불일치 -> 중립). stop 은 래치 후 같은 잠금에서 중립 즉시 게시.
     test_threads: 겹친 주기 포함, 게시 순서 기준 불변조건, 계산-게시 사이 무작위 지연. TSan 0
- 7: DriveConfig.fp 단일 출처 (LiDAR·Safety·CorridorPlanner·미션 front_x/rear_x). AvoidConfig half/front/rear, yaml front_x/rear_x/self_tol 삭제.
     ControlState: 게시 시각·세대·경로 ID·센서 stamp·조향 게시·폐기 누계·스캔 진단. lane.csv: 좌우 경계·관측선
- 회귀: ctest 8/8, test_drive/obstacle/branch/crosswalk 0 FAIL (수치 변화 2건: 정지 위치 7~8 mm 앞당김 = 1번 보수화)

### 6, 7(시험) — 완료
- 6: CorridorPath::step 기존 경로 우선 유지 (unsafe·clearance 즉시, ahead<1.4, 경계·끝정렬 2프레임 연속). keep 파라미터 [가정]
     Arbiter: 신규 경로 verify + trackable 검사, 실패 시 new_rejected_kept/stop. G2 전부 실패 시 g2_fail_kept 또는 검증 승인
     수정 전 test_keep 6 FAIL (R3_pre_keep_6391abc.txt) → 0. 회피 승인 41→2 등 [합성] (R3_fixes.txt 2절)
- test_g2 2건: 구 기대값(검증 전부 실패해도 신규 승인)이 R3 정책과 충돌 -> FakeProvider veto_y/veto_curved 로 원 의도 분리, 전부 실패는 정지 기대로 변경
- 7: branch_then_obstacle_pass(갈림길 합류 후 2차로 구간 장애물, 합성 가정), popup_on_kept_path(응답 .060 s)
- 2: self_filter_check.py (오프라인, 자동 적용 없음). 설치 스크립트가 ~/tt02_run80_ws/tools/analysis 로 복사
- 최종 회귀: ctest 9/9, 전 시험 0 FAIL, TSan 2회 0, 노드 모의 컴파일 drive/recorder/perception 경고 0(hw 모의 헤더 부족으로 미실시, 소스 변경 없음), 파라미터 대조 mismatch 0

## R3.1 (실차 기록 run80_20261211_202026 문제만 수정) — 완료
- 사용자 지시: 실제 추종 경로 기준 막힘 판정만 수정. CorridorPlanner·코너·횡단보도·안전·공통 구조 유지. BEV/LiDAR 영상 녹화 복원 금지. 사후 분석용 수치만 기록
- 1차안(차선·원호·유지 경로 모두 적용, 진입 즉시): 직선 시나리오 결과 변화(avoid_run78a_like min_clear .236 -> .109 등),
  실차 재생에서 085.12 s 조기 진입 후 계획 불가 -> 코너 도중 정지. 폐기
- 최종안: 원호 추종 중에만 판정, 원호 기준만 막힘이면 계획 가능 시 진입·불가 시 감속(v_block)+원호 유지, 진입 직후 종료 보류
- 결과: docs/results/R3_1_fix.txt, R3_1_final_regression.txt. 도구: tools/replay/replay80.cpp(+build_replay.sh), plan_probe.cpp

## R3.1a 증분 업데이트 도구 (update_run80.sh)

- 사용자 지시: 매번 전체 설치 대신 증분 업데이트. install_run80.sh는 최초 설치·복구용으로 유지
- 추가: tt02_run80_ws/update_run80.sh, tt02_run80_ws/VERSION(R3.1a). make_manifest.sh에 두 파일 포함. 주행 코드 변경 없음
- 시험: x86 가짜 HOME + 가짜 colcon(의존 순서·타임스탬프만 흉내)에서 실시. 결과 docs/results/R3_1a_update_tool.txt
- 미검증: Jetson 실제 colcon 증분 빌드·재링크, 실제 ROS2 메시지 재생성

## R3.1b 원호 추종 중 장애물 진입 규칙 통일 (A안)

- 사용자 지시: A안만. 원호 추종 중 lane_blocked·path_blocked 모두 회피 경로 확보 후 진입, 실패 시 0.25 m/s 감속 + 원호 유지. B·C안 미적용, 다른 알고리즘 변경 금지
- 변경: LocalRoad.on_arc, ObstacleMission trigger/advise_idle(+깜빡임 감속 유지 obstacle_mem_s), test_path_block M3 개명·M6~M10 추가
- 결과: docs/results/R3_1b_fix.txt. 기존 회귀 R3.1 과 동일, 실차 2개 기록 재생 확인. 실차 폐루프 미검증

## R3.1c 카메라 연속 검출 장애물 반영(A안) + 원래 차로 복귀 우선(B안)

- 사용자 지시: A·B안 함께. CorridorPlanner·도로 모델·코너·안전·다른 미션 유지, 실차 기록 223520 기반 검증, 증분 업데이트 스크립트 반영. LiDAR 유효시간 연장·배치 암기 금지
- 변경: CamObstacleTracker(신규), drive_core 가상 점 병합, CorridorPlanner pref_lane 인자, CorridorPath 복귀 재계획, ObstacleMission 원래 차로 기억·통과 판정, 파라미터 20개 [가정]
- 결과: docs/results/R3_1c_fix.txt. ctest 11/11. 223520 재생은 여전히 정지(더 이른 무충돌 정지 판정). 실차 폐루프·Jetson 미검증

## R3.1d 장애물 확인 정합(A안) + 갈림길 인식·경로 분리(B안) + 분기 경로·합류부 (R3.1b 기반)

- 사용자 지시: R3.1c 코드 제외, R3.1b 기반. LiDAR 점 제외·안전 기준 완화 금지, 기존 회피·코너 알고리즘 유지, lidar_x 0.213, 증분 업데이트 반영
- 변경: 카메라 매칭 군집 기준 장애물 확인(obstacle_blocking), 분기 경로 생성 후 기존 충돌 검사로 진입 판정, 점선쌍 사이 V 꼭짓점 예외,
  V 다리·외곽선 기반 분기 기준선(pair_center / 26 cm offset) + hermite_bridge 연결, 섬 노란선이 보이는 동안 BRANCH 유지·BRANCH 중 코너 추적 미누적
- 결과: docs/results/R3_1d_work.txt (1~5단계). ctest 10/10, 실차 기록 003813 재생에서 52.80 s B 분기 진입(기둥 이격 약 .46 m). 실차 폐루프·Jetson 미검증

## R3.1e 갈림길 외곽선 추종 + 시야 기반 종료 (R3.1d 기반)

- 사용자 지시: A 왼쪽 / B 오른쪽 외곽선 안쪽 26 cm offset, 진입~합류 같은 외곽선 지속 추종(위치·방향·연속성), 섬 경계선은 인식·종료 판단에만 사용,
  BRANCH 중 원호 비활성, 종료 = 역 V 이력 + 역 V 미관측 + 정상 차선쌍(exit_pair_evidence) + 연결·충돌 검사 동시 유지, 꼭짓점 world 좌표·통과 거리 미도입,
  branch_max_m·외곽선 유실로 코너 추종 활성화 금지, 기존 코너·회피 유지, 023723·003813 검증, A/B
- 변경: mission_paths.cpp BranchMission(외곽선 추적·역 V 판정·종료), exit_pair_evidence 공개, branch_min_m/branch_max_m 삭제, test 깔때기 합류 시뮬·A/B 시험
- 결과: docs/results/R3_1e_branch_outer.txt. ctest 10/10, test_branch 시나리오 16·단위 11 전부 PASS. 023723 재생 조기 종료 없음(R3.1d 52.25 s 종료 → 없음), 003813 진입 52.80 s 유지.
  실차 합류 후 복귀·Jetson·실차 폐루프 미검증

## 로그 업로드 도구 (log80 → 비공개 GitHub Releases, 주행 코드 변경 없음)

- 추가: tools/logs/upload_log80.sh, fetch_log80.sh, docs/LOG_UPLOAD.md. install_run80.sh 의 log80 명령이 업로드 도구 호출, make_manifest 에 tools/logs 포함
- 시험: GitHub API 모의 서버로 업로드·분할·재시도·이전 자산 정리·손상 감지·실패 시 보존·받기 확인, 실제 저장소 대상 --setup(비공개 확인) 확인
- 미검증: 이 세션 정책상 실제 Release 생성 불가 -> Jetson 에서 첫 실제 업로드로 확인 필요


## R3.1f 갈림길 합류 후 일반 주행 복귀 + 외곽선 추적 개선 (R3.1e 기반)

- 사용자 지시: 갈림길 종료 판정에서만 exit_pair_evidence 0.85 m 시작점 제한 해제(인자), BEV 전체 전방 차선쌍 중앙 경로 + 기존 hermite 연결·충돌 검사,
  외곽선 추적은 직선 연장·전체 방향차 대신 직전 형상과의 겹침 구간 위치·국부 방향·연결성, 기준 완화·새 상태·파라미터 최소화, 다른 미션 변경 금지, 035611 기준 검증
- 변경: exit_pair_evidence(near 인자: 시작점·차량 위치 조건), 종료 단계(BRANCH:exit)에서 연결 경로 추종 후 근거리 차선쌍 관측 시 LANE 인계,
  track_outer 겹침 기반 재작성 + merge_outer(앞쪽만), reverse_v 섬 경계선 기준에 외곽선 근거리 끝점 포함, LaneFollow keep 인계 1주기 유지
- 결과: docs/results/R3_1f_branch_exit.txt. ctest 10/10, test_branch 시나리오 16·단위 16 PASS, 다른 시험 R3.1e 와 동일.
  035611 재생 58.65 s 종료·경로 유실 없음, 외곽선 유실 0. 023723·003813 회귀 없음. 짧은 깔때기(fun_L <= .65) 폐루프 FAIL 은 R3.1e 와 동일(미해결).
  실차 폐루프·Jetson 미검증

## R3.1g 장애물 미션 판단 기준 통일 (R3.1f 기반)

- 사용자 지시: 진입·유지·종료를 카메라-LiDAR 매칭 대상 기준으로 통일, 프레임 미수신과 실제 해제 구분, 미션 종료와 경로 주행 가능 판단 분리,
  표지 기둥 예외 금지, 안전 기준·다른 미션 변경 금지, 051441·035611·003813 검증
- 변경: ObstacleMission 매칭 대상 기억(target_w_) + target_blocked(기존 lane_blocked/path_blocked 재사용)을 진입·종료·확인 전 감속에 적용. 파라미터 추가 없음
- 결과: docs/results/R3_1g_obstacle_target.txt. ctest 10/10, 단위 E1~E3·폐루프 3종 추가 PASS, 기존 폐루프 출력 R3.1f 와 동일.
  051441 재생 avoid_done 7.25 -> B 진입 7.55, 035611·003813·023723 행 단위 동일. 실차·Jetson 미검증


## R3.1h 주행 판단 단순화 (R3.1g 기반)

- 사용자 지시: 장애물·A/B·섬 동시 판단, 기본 경로 안전성·목표 적합성으로 공통 계획기 사용 결정, 장애물 진입 A안(카메라 확인) + 모든 물체 충돌 검증,
  A/B 목표 차선 변경은 카메라 장애물과 무관, 대상 기억은 종료 필수조건에서 제거(사각지대 안전 확인), 섬 부분 유실·미관측·꼭짓점 이후 횡단 검증,
  목표 고비용과 도달 불가 구분, 두 차선 이동은 실제 경로 존재로 판단, 신규·유지·연결 경로 공통 검증, 코너·라바콘·신호등·갈림길 내부/합류 유지,
  대체된 판단 조건·중복 함수 삭제, 비교 시험 코드 tools/ 보존, 합성·재생·전체 회귀
- 변경: 기본 경로 rollout 차체 영역 판단(진입·감속), CorridorPlanner 목표(goal/goal_hard/goal_state), ObstacleMission 공통 계획 모드(OBSTACLE / OBSTACLE:goal)
  + 검증된 차선 후보 인계, BranchMission A/B 거리 창·섬 경계 기억·공통 검증, path_blocked·target_blocked·exit_odo_·arc_block_t_ 삭제
- 결과: docs/results/R3_1h_behavior_planning.txt. ctest 10/10, test_obstacle 23·test_branch 42 PASS.
  재생 1차에서 섬 경계 검사 회귀(035611 BRANCH 6 s 거부) 발견 -> 섬 경계 = 도로 경계 허용 + 같은 선 관측 교체로 수정, 최종 BRANCH 경로 없음 R3.1g 와 같은 수준.
  실차·Jetson 미검증

## R3.1i 갈림길 합류 인계: 경로 연속성 판단 (R3.1h 기반)

- 사용자 지시: 차량 횡편차·방위 대신 합류 경로와 전방 차선 경로의 위치·방향 연속성으로 인계, PathArbiter 승인 후 LANE 전환, 인계 직후 경로 급변 방지,
  한쪽 차선 유실 시 남은 차선 + 차로폭, 합류 직후 90도 코너, 불필요 조건 삭제, 진입·A/B·내부 주행·충돌·섬·경로 유실 정지 유지
- 변경: 합류 단계 차선 후보(LaneFollow) 생성·코너 추적 시작, 같은 통로면 차선 후보를 인계 경로로 제출(finalize 승인 확인), 아니면 차선 후보 연결 합류 경로, 없으면 외곽선 경로.
  handover_·exit_odo_·exit_w_·LaneFollow Branch 출처 유지 규칙 삭제. sim_world 섬 도로 차선 색·단일선 중심선 결함 수정
- 결과: docs/results/R3_1i_merge_handover.txt. ctest 10/10, test_branch 50 PASS (합류 9 신규). 220116 재생 경로 유실 없음. 실차·Jetson 미검증


## R3.1j 장애물 회피 계획: 좁은 엇갈림 배치 대응 (R3.1i 기반, 실차 234411)

- 사용자 지시: DP 기울기 .5→.8·곡률 단계 2→3 (실제 조향 한계·변화율·rollout 검증 유지), 차로 통로 막힘 조기 계획 + 카메라 확인의 기존 경로 종속 확인(같은 군집 원칙 유지),
  계획 실패 시 계속 접근 문제, 최적 경로 검증 탈락 시 제한적 대체 후보, 실제 속도·초기 방위·조향 상태 폐루프 검증, 여유 .05·충돌 검사·A/B 제약 유지, 합류·코너 무변경
- 변경: AvoidConfig max_slope .8·max_dslope_cells 3·alt_lead .15(대체 후보 1회), DP 점유 여유 캐시(결과 동일, 계산량 복원), 장애물 확인·진입 = 기본 경로 또는 차로 통로
  (corridor_ahead 2.0, 코너 원호 중 제외), 확인 장애물 계획 불가 시 block_hold_m .8 에서 정지·재계획. sim_world 초기 방위(yaw0), test_obstacle 234411 근사 7종
- 결과: docs/results/R3_1j_obstacle_planning.txt. ctest 10/10, test_obstacle 30 PASS (234411 근사 6 통과 + 코너 출구 1.2 m 무충돌 정지 = 알려진 한계).
  R3.1i 는 234411 근사 7종 모두 0.17 m 정지. 실차 234411 재생: 실제 조향(k −0.86) 상태에서 계획 불가 지속 → 0.78 m 접근 중단 (통과 불가). 실차·Jetson 미검증
