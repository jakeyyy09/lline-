# TT-02 Run80 PROJECT_STATUS

새 채팅은 이 문서 → 최신 코드(브랜치 `claude/beautiful-ride-l9b7rs`) → 최신 로그 순으로 보면 바로 이어서 작업할 수 있다.
코드 수정이나 주행 분석이 끝날 때마다 이 문서를 갱신한다.

표기: **[확인]** 로그·재생으로 확인 / **[재생]** 기록 재생(개루프)에서만 확인 / **[폐루프]** 가정 형상 합성 시험에서만 확인 / **[미검증]** 실차 미확인 / **[가정]** 실측 안 한 설정값

---

## 1. 현재 버전

| 항목 | 값 |
|---|---|
| 버전 | R3.1i (`tt02_run80_ws/VERSION`) |
| 커밋 | R3.1i: 갈림길 합류 인계 경로 연속성 판단 (`git log -1` 로 확인. 직전 R3.1h = 6f2299a, Jetson 설치·실차 1회) |
| 최신 실차 기록 | run80_20261214_234411 (R3.1i, 설치본 9ad547d 일치, lidar_x 0.170 적용 확인) |
| 다음 작업 | 첫 장애물 배치 실측 → 계획-추종 일치 수정 여부 결정 (§8) |

## 2. 코드 구조

- 실시간 코드는 C++, YOLO(TensorRT)만 Python.
- `tt02_run80_ws/src/`
  - `tt02_core`: ROS 무관 핵심 로직(정적 라이브러리). 단위·폐루프 시험(`test/`)
    - 인지: `bev.cpp`, `lane_extractor.cpp`, `lane_geom.cpp`, `fork.cpp`, `corner.cpp`, `cone.cpp`
    - 경로: `mission_paths.cpp`(미션별 경로), `avoid.cpp`, `g2_join.cpp`, `path_arbiter.cpp`, `tracking.cpp`
    - 미션: `mission.cpp`, `mission_manager.cpp`, `mission_speed.cpp`
    - 안전: `safety.cpp`(SafetySupervisor), `drive_core.cpp`
  - `tt02_hw`: hw_driver (PCA9685 PWM, 엔코더) 50 Hz
  - `tt02_perception`: 카메라·BEV·차선, 3 스레드 + Python YOLO 작업자
  - `tt02_drive`: drive_node (plan 20 Hz / steer 30 Hz / control 50 Hz)
  - `tt02_recorder`: 주행 기록
  - `tt02_msgs`, `tt02_bringup`(launch, `config/run80.yaml`)
- `tt02_run80_ws/install_run80.sh`, `update_run80.sh`: 설치·증분 업데이트(무결성 검사, 자동 롤백)
- `tools/logs/`: `upload_log80.sh`(Jetson → 비공개 Releases), `fetch_log80.sh`
- `tools/replay/`: `replay80.cpp`(기록 개루프 재생), `build_replay.sh`
- `tools/analysis/`, `tools/regression/`: 분석·회귀 스크립트
- `tools/plan_cmp/`: 경로계획 후보 비교 시험 (DP0 / DP+목표 / Frenet 5차 / 폐루프 rollout, 같은 조건, `run_plan_cmp.sh`)
- `docs/`: `ARCHITECTURE_Run80.md`(설계), `PROGRESS_R3.md`(작업 이력), `results/`(단계별 검증 기록)
- Run78A 및 이전 버전: 변경 금지(백업 보존). 원본은 공개 저장소에 올리지 않음.

## 3. 차량 제원·센서 설정 (`run80.yaml`)

| 구분 | 값 |
|---|---|
| 조향 PWM | center 1730 µs (min 1480 / max 1980) |
| 구동 PWM | neutral 1500, max 1750, brake 1350 µs |
| 엔코더 | 286.75 counts/m [실측 잠정] |
| 차체 | front .31 m, rear .08 m [가정], half_width .09 m |
| LiDAR | RPLIDAR 10 Hz, lidar_x .213 m [실측 2026-12-12], angle_offset 180° |
| 카메라 | /dev/video0 30 fps, BEV x_max 1.80 m, 표지판 10 Hz, sign_conf .25 |
| I2C | PCA9685 /dev/i2c-7, addr 64 |
| 차로 | lane_width .52 m, lane_hold .45 m / 1.2 s |
| 경로 | path_lat_accel .09, k_rate_max 2.5 |
| 안전 | scan age ≤ .30 s, pose age ≤ .15 s, margin .05 m, decel .60, latency .15 s [가정], min_beams 360, min_valid 100 |
| 도로 모델 | road_max_age 1.2 s, road_max_m 1.0 m |
| 속도 | cruise .5, obstacle .30, cone .25, branch .25, creep .12, block .25 m/s |
| 갈림길 | A=왼쪽, cooldown 3.0 m, v_branch_search .15 [가정], stop_gap .60 [가정], A/B 창 .5 m·비 2.0·최소 2.0 [가정] (R3.1h) |
| 공통 계획 목표 | w_goal 200 [가정], 섬 같은 선 판정 .10 m [가정] (코드 상수, R3.1h) |

## 4. 확정 알고리즘 (실차 확인분, 변경 금지)

| 기능 | 상태 | 근거 기록 |
|---|---|---|
| 출발·감속구간·정지선·신호 대기 | [확인] | 051441, 035611 |
| 코너 원호 추종 | [확인] | 051441 |
| 장애물 진입(LiDAR 차단 + 카메라 매칭, R3.1d A안) | [확인] | 051441, 035611 (R3.1g·R3.1h 에서 판단 방식 변경: 실차 미검증) |
| 장애물 회피 경로·충돌 검사 | [확인] (38.55 s 순간 재계획 1회) | 051441 |
| 갈림길 인식·분기(pair_center / 외곽선 26 cm offset, Hermite 연결) | [확인] | 035611 |
| SafetySupervisor 정지 기준 | [확인] | 전 기록 |
| log80 업로드(비공개 Releases) | [확인] | 035611, 051441 |

## 5. 변경 금지 사항

- 기존 충돌 검사·안전 기준 완화, LiDAR 점군 임의 제외 금지
- LiDAR 유효시간 연장·타임스탬프 갱신만으로 문제 해결 금지
- 트랙 경로·장애물 배치 암기 주행 금지
- 시스템 실행과 차량 출발 분리 유지. 검증 중 실제 모터 임의 구동 금지
- Run78A 및 이전 버전 변경 금지(백업)
- 불필요한 기능 추가·전체 리팩터링 금지. 새 예외·상태·파라미터보다 기존 함수 재사용 우선
- 정상 동작 알고리즘(§4) 변경 금지. 최신 로그에서 실제 발생한 문제만 수정
- 명령 유지: run80, start, stop, status80, log80. BEV/LiDAR 영상 기록 복원 금지
- 작업 속도 개선을 이유로 주행 알고리즘 변경 금지
- 공개 저장소에 원본 로그·Run78A 원본·토큰 커밋 금지 (토큰: Jetson `~/.tt02_run80/github_token`, 600)
- 측정하지 않은 개선율 표기 금지. 단위시험 통과 ≠ 주행 성공

## 5-1. 작업 속도 원칙 (2026-12-14 사용자 지시, 모든 코드 수정에 적용)

목표: 검증 생략이 아니라 중복 분석·중복 계산·불필요한 시험 제거. 안전 기준과 필수 검증은 유지.

1. 확정 알고리즘(§4, 승인된 설계)은 새 근거(실차 기록 실패, 재현 시험 실패) 없이 다시 비교하지 않는다.
2. 기존 분석·시험 결과(`docs/results/`, 재생 CSV)를 재사용한다.
3. 수정 대상과 직접 관련된 코드만 분석한다. 매번 전체 코드를 재분석하지 않는다.
4. 변경 범위에 맞는 시험만 선별 실행한다 (아래 표).
5. 실패한 시험은 그 시험(시나리오 단위 인자)부터 다시 실행한다. 수정 중 전체 시험 반복 금지.
6. 공통·안전 기능 변경 시 커밋 직전 전체 회귀 1회.
7. 독립 시험·재생은 병렬 실행 (`ctest -j`, 기록 재생 4종 동시).
8. 오래 걸리는 비교 시험(`tools/plan_cmp`, CL 포함 약 25분)·대규모 시뮬레이션은 결과가 설계 결정을 바꿀 수 있을 때만 실행. 실행 전 예상 시간 보고.
9. 기존 빌드 디렉터리(증분 빌드)·ccache·`build_replay.sh`·기존 분석 스크립트 재사용. 처음부터 다시 빌드하지 않는다.
10. 요청과 무관한 추가 개선은 하지 않고 §7 문제 목록에 기록만 한다.
11. 검증 중 문제 발생 시 해당 원인 중심으로 수정. 전체 구조 재분석 금지.
12. 진행 중 단계와 남은 작업을 짧게 중간 보고한다.

| 변경 범위 | 필수 시험 |
|---|---|
| 장애물 미션·회피 경로 | test_obstacle, test_path_block, 관련 기록 재생 |
| 갈림길·섬·A/B | test_branch, 관련 기록 재생(035611·051441·003813·023723 중 해당) |
| 코너·차선 | test_corner, test_drive, 관련 기록 재생 |
| 신호·정지선 | test_crosswalk |
| PathArbiter·CorridorPlanner·SafetySupervisor·DriveCore (공통·안전) | 관련 시험 후 커밋 직전 전체 ctest + 4종 재생 |
| 문서·설정 설명만 | 시험 없음 (MANIFEST 대상이면 재생성) |

## 6. 최신 주행 결과: run80_20261214_234411 (R3.1i)

상세: `docs/results/R3_1i_real_run_20261214_234411.txt`

| 구간 | 결과 |
|---|---|
| LiDAR 설정 | lidar_x 0.170 적용 [확인]. 0.213 으로 재계획해도 같은 실패 [재생] → 원인 아님 |
| 첫 장애물 | **진입 실패**: 엇갈린 다중 상자, 통로 폭 약 0.36 m(필요 0.28). DP 경로는 있으나 추종 rollout 최소 이격 0.010 m < 0.05 → verify_collision / no_corridor → blocked_no_plan → 0.17 m 정지, 충돌 없음 [재생] |
| 합류 인계 (R3.1i) | 도달 못함, 실차 미확인 |

## 6-1. 이전 주행 결과: run80_20261214_220116 (R3.1h)

상세: `docs/results/R3_1h_real_run_20261214_220116.txt`

| 구간 | 결과 |
|---|---|
| 장애물 진입 | 317.03 s odo 4.27 OBSTACLE [확인] |
| 갈림길 진입 | 328.53 s odo 7.50 BRANCH:committed (B, OBSTACLE에서 직접) [확인] |
| 합류(BRANCH:exit) | 338.68 s odo 10.06 진입 [확인] |
| 합류 후 복귀 | **실패**: 정상 차선쌍 판정 실패 → 출구 경로 유지 1.2 s 만료 → 343.6 s 경로 유실 정지 [확인·재생] |

## 6-2. 이전 주행 결과: run80_20261212_051441 (R3.1f)

상세: `docs/results/R3_1f_real_run_20261212_051441.txt`

| 구간 | 결과 |
|---|---|
| 출발·감속·정지선·신호 | 정상 [확인] |
| 코너 | 정상 [확인] |
| 장애물 진입·회피 | 정상, 38.55 s 순간 재계획 1회 [확인] |
| 장애물 종료 | **실패**: 섬 꼭짓점 표지 기둥(LiDAR 군집)이 `road.blocked` 를 유지 → avoid_done 미발생 [확인] → R3.1g 수정 [재생 확인, 실차 미검증] |
| 갈림길 | 미진입(OBSTACLE 유지), odo 7.97 정지 [확인] |

## 7. 문제 목록

### 7-1. 해결됨 (실차 확인)
- 갈림길 진입·분기 경로 (R3.1d~e, 035611)
- 카메라 장애물과 LiDAR 다른 물체 오매칭으로 인한 진입 (R3.1d A안, 035611·051441 진입 정상)

### 7-2. 원인 확인·미수정
| 문제 | 근거 | 상태 |
|---|---|---|
| (R3.1h 에서 정렬 종료 조건 삭제: 복귀 = 검증된 차선 후보) 회피 경로가 비매칭 물체까지 피하며 OBSTACLE 유지 | R3.1f·R3.1g 문제 | R3.1h 재생에서 인계 .35~.69 m 빨라짐, 실차 미검증 |
| 갈림길 V 거부(obstacle_scene/obstacle_matched)가 위치 무관 → 지나친 옆 상자가 진입 지연 | [재생] 051441 약 1 s / .3 m 지연 후 진입 | 실패 근거 없음, 미수정 |

| 좁은 통로(약 0.36 m) 엇갈림 배치에서 회피 진입 불가: DP(이상 추종 가정) 경로가 추종 rollout 검증에서 탈락, 재탐색 구조 없음 | [재생] 234411, 0.6 m 앞 계획 가정도 이격 0.047 < 0.05 | 배치 실측 후 수정 여부 결정 (여유 축소 금지) |
| 횡단보도 출발 직후 곡선에서 도로 모델 불안정 (방위 ±20° 프레임 반전) → 계획 시도 지연 | [재생] 234411 odo 5.2~6.05 | 주원인 아님, 미수정 |

### 7-3. 수정했으나 실차 미검증
| 항목 | 버전 | 검증 수준 |
|---|---|---|
| 갈림길 합류 인계 = 경로 연속성(현재 경로·차선 후보 같은 통로) + PathArbiter 승인 후 전환, 합류 경로 = 차선 후보 연결 (220116 합류 후 정지 대응) | R3.1i | [폐루프] 합류 9 시나리오(큰 횡편차·코너·차선 유실), [재생] 220116 경로 유실 없음 (개루프라 인계 시점 미확인), ctest 10/10 (docs/results/R3_1i_merge_handover.txt) |
| 주행 판단 단순화: 기본 경로 rollout 차체 영역 판단, 공통 계획 모드(장애물·목표 차로 변경), 검증된 차선 후보 인계, DP 목표(goal_hard/goal_state), 섬 경계 기억, A/B 거리 창 | R3.1h | [폐루프] 섬 8 시나리오·센서 공백 2 시나리오, [단위] test_path_block 재작성, [재생] 4 기록 BRANCH 경로 없음 R3.1g 수준 (docs/results/R3_1h_behavior_planning.txt) |
| 장애물 진입·종료·확인 전 감속 = 카메라-LiDAR 매칭 대상 기억 기준 (051441 갈림길 앞 정지 해결) | R3.1g | [재생] 051441 avoid_done 7.25 → B 진입 7.55, 035611·003813·023723 동일, [단위] E1~E3, [폐루프] 카메라 중단·LiDAR 전용 |
| 갈림길 종료: 전방 차선쌍 중앙 경로로 일반 주행 복귀 | R3.1f | [재생] 035611, [폐루프] |
| 외곽선 겹침 기반 추적(.10 m / 20° / .20 m, 연결성) | R3.1f | [재생] 035611·023723, [폐루프] |
| 역 V 섬 경계 선택(x0에 외곽선 앞끝 포함) | R3.1f | [재생] |

### 7-4. 미해결·미분석
| 문제 | 상태 |
|---|---|
| 짧은 깔때기(fun_L ≤ .65 m) 폐루프 FAIL (035611 실제 꺾임에 해당) | 미해결 [폐루프] |
| 38.69 s 급조향 k −0.14 → +0.90 (회피 재계획 직후) | 원인 상세 미분석 [추정: 새 회피 경로 승인] |
| 합류 직후 횡이동 중 코너 원호 고정 시 조향 단차 .51~.60 1/m (일반 코너 .06) | 기존 원호 승인 규칙(추종 가능성 검사 생략). 코너 알고리즘 변경 금지로 미수정 [폐루프] |
| 깔때기 끝 .2 m 안 코너: 합류 단계 진입 전 경로 유실 정지 | 갈림길 내부(외곽선 경로) 범위, 미수정 [폐루프] |
| 코너 원호 고정 전 안쪽선 유실 시 LANE 후보 없음 → 정지 | 기존 코너 동작 [폐루프] |
| A_way/B_way 동시 검출 시 방향 혼선 | R3.1h 거리 창 판정, [폐루프] 오검출 선행·꼭짓점 이후 반대 표지만 확인 |
| 섬 경계 BEV 관측 편차 | 재생 4 기록에서 같은 다리 .04~.10 m [확인]. 다른 조건 분포 모름 |
| 023723 개루프 재생에서 실차 LANE 전환 후 BRANCH 유지 → 경로 없음 | R3.1g(700.05)·R3.1h(699.55) 공통. 개루프 발산 구간 [재생] |
| Jetson 업데이트 단계별 실측 시간 | 미확보 (업데이트 끝의 `소요 시간` 줄 필요) |
| CUDA·TensorRT·ROS2·하드웨어 동작 | 이 환경에서 검증 불가 |

## 8. 다음 작업
1. 첫 장애물 배치 실측: 중앙 상자 왼쪽 모서리 ~ 왼쪽 차로 상자 오른쪽 면 횡 간격, 상자 깊이 (234411 실패 판정 근거)
2. (승인 대기) 왼쪽 회피 → 중앙 복귀 경로 허용: DP 형상 제한 완화(max_slope .5→.8, max_dslope_cells 2→3, 검증·여유 유지) + 진입 판단 앞당김(차로 통로 막힘 기준). 단독 완화는 실제 진입 시점(488.33)에서 실패 [재생] (결과 문서 §7)
3. R3.1i 합류 인계(BRANCH:exit → LANE)·합류 후 코너는 실차 미확인 유지
4. 업데이트 끝의 `소요 시간`·`ccache` 줄로 Jetson 업데이트 병목 판단

## 9. 작업 재개 방법

```bash
# 로그 받기 (비공개 저장소, gh 인증 필요)
bash tools/logs/fetch_log80.sh jakeyyy09/tt02-run-logs latest <dir>
# 코어 빌드·시험
cmake -S tt02_run80_ws/src/tt02_core -B <build_core> -DCMAKE_BUILD_TYPE=Release -DTT02_CORE_TESTS=ON
cmake --build <build_core> -j8 && (cd <build_core> && ctest -j8)
# 기록 재생 도구
bash tools/replay/build_replay.sh <build_core> <outdir>
# 경로계획 후보 비교 (합성, 수 분)
bash tools/plan_cmp/run_plan_cmp.sh <build_core> <outdir>
# MANIFEST 재생성 (소스 변경 후 필수)
bash tools/install/make_manifest.sh
```

Jetson 업데이트·업로드:
```bash
cd ~/lline- && git pull
bash ~/lline-/tt02_run80_ws/update_run80.sh
log80   # 주행 후 로그 업로드
```

검증 원칙: 소규모 미션 수정 = 관련 로그 재생 + 관련 시험 / 공용·안전 변경 = 전체 회귀. 재생·폐루프·실차를 구분해 기록.

## 10. 갱신 이력
| 날짜 | 내용 |
|---|---|
| 2026-12-12 | 최초 작성 (R3.1f, 051441 분석 반영) |
| 2026-12-12 | R3.1g 장애물 미션 판단 기준 통일 (docs/results/R3_1g_obstacle_target.txt) |
| 2026-12-14 | §5-1 작업 속도 원칙 추가 |
| 2026-12-14 | R3.1h 주행 판단 단순화 (docs/results/R3_1h_behavior_planning.txt, 단계 기록 R3_1h_work.txt) |
| 2026-12-14 | 220116(R3.1h) 실차 분석: 갈림길 출구 인계 실패 정지 |
| 2026-12-14 | R3.1i 갈림길 합류 인계 경로 연속성 판단 (docs/results/R3_1i_merge_handover.txt) |
| 2026-12-14 | LiDAR 재장착: lidar_x 0.213 → 0.170 (사용자 실측, 높이 0.123 m·pitch +0.5° 기록용) |
| 2026-12-14 | 234411(R3.1i) 실차 분석: 첫 장애물 좁은 통로 계획 불가 정지, LiDAR 위치 원인 아님 (plan_probe LX·rollout 최소 이격 출력 추가) |
