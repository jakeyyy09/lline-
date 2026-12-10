# Run80 진행 기록 (중단 후 재개용)

재개 방법: 이 파일과 `docs/ARCHITECTURE_Run80.md`를 먼저 읽는다. 원본 입력(Run78A 소스·로그 3종)은 저장소에 커밋하지 않음(공개 저장소이므로 원본 로그 비공개 유지). 재개 시 원본 3종을 다시 첨부해야 기록 재현 검증을 반복할 수 있음.

## 12단계 체크리스트

| # | 단계 | 상태 | 산출물 |
|---|---|---|---|
| 1 | 소스·실행구조 분석 | 완료 | docs/ANALYSIS_Run78A.md §1 |
| 2 | 수정 전 성능·실패원인 | 완료(기록 기반) | docs/ANALYSIS_Run78A.md §2~6 |
| 3 | 아키텍처 설계·코드 수정 | 진행 중 — tt02_core 완료(차선추출·코너·미션·정지·회피·안전·속도·DriveCore). ROS 노드/메시지/launch/설치 스크립트 미완 | tt02_run80_ws/src/tt02_core |
| 4 | C++ 컴파일·단위테스트 | tt02_core 부분 완료 (x86, g++). ROS 패키지 컴파일 미검증 | docs/results/step4_corner_crosswalk.txt |
| 5 | 회귀 테스트 | 차선 추출 C++ vs 원본 Python: 합성 122프레임 완전 일치(코너 안쪽선·inner_lost·점선 병합·지그재그·단일선·정지선) | tools/regression/ |
| 6 | Run78A 실패 로그 재현 | 안전검사 재현 완료(19→18 허가/1 정지) | ANALYSIS §8 |
| 7 | 횡단보도 접근·정지 | 합성 폐루프 완료: 정지간격 평균 5.07 cm(coast 0.03 일치 가정) / 7.2 cm(로그근사 모델), 다중제동 0, 재가속 0. 실차 미검증 | docs/results/step4_*, step7-10_* |
| 8 | 장애물 폐루프 시뮬레이션 | 합성 폐루프 완료(직선 3차로 7종, Run78A 근사배치·실패시점 상태 포함): 충돌 0, 정렬 ±5 cm/±3°. 곡선 도로 위 장애물 미시험 | docs/results/step8_*, step7-10_* |
| 9 | 방향 정렬·경로 연속성 | 합성 완료: 좌/우 90° 코너(안쪽선 가림 포함)·S자 이탈 0, 횡오차 max 0.103 m; 회피 계획간 횡변화 p95 ≤0.023 m | docs/results/step7-10_* |
| 10 | 센서 단절·충돌 시 안전정지 | 합성 완료: 스캔 단절/자세 단절/차선 3 s 소실/돌발 장애물 → 정지·무충돌, 차선 0.4 s 공백은 주행 유지 | docs/results/step7-10_* |
| 11 | 런타임 Python 의존성 검사 | 미착수 | |
| 12 | 통합 빌드·설치 스크립트 | 미착수 | |

## 검증 환경 제약 (이 작업 환경)

- x86_64 클라우드 컨테이너. ROS2 apt 저장소 접근 불가 → **ROS2 노드 빌드·실행 검증 불가**.
- CUDA/TensorRT/카메라/LiDAR/PCA9685/엔코더 없음 → **해당 항목 미검증**.
- 검증 가능한 것: ROS 비의존 C++ 코어(`tt02_core`) 컴파일·단위테스트·기록 재현·폐루프 시뮬레이션.

## 작업 로그

- (1) 분석 도구 4종 작성, Run78A 로그 분석 완료.
- (2) tt02_core 1차 작성, SafetySupervisor 기록 재현 완료. 자기차체 점군 가설 기각·정정.
- (3) LaneExtractor(lane_logic.py) + 정지선 검출 C++ 이식, 원본과 회귀 일치 확인.
- (4) CornerTracker 이식(fit_inner r61, plan_arc, 2프레임 확인, blind 예산, 출구 2프레임) + 합성 코너 테스트.
- (5) 미션 시퀀서 이식(Debouncer/서행/정지선/경로미션). 정지선: 촬영시각 odo 고정 + 제어주기 남은거리 + 단조감소 프로파일(감속 0.3 가정) + 위치 지수평균(0.35). 표지판 누락 시 갈림길 기본방향(branch_fallback_default).
- (6) 통과공간 회피계획기(CorridorPlanner) 작성 — lattice 대체. 종방향 모델 로그 근사(tools/... 스크래치, 수치는 sim_plant.hpp 주석).
- (7) DriveCore(계획20/조향30/제어50 Hz 분리, PathArbiter 단일화) + 폐루프 통합 시험 17종 PASS (test/test_drive.cpp, test/sim_world.hpp).
- 다음: tt02_msgs, ROS 노드(perception/drive/hw/recorder), YOLO 사이드카, launch, 설치 스크립트, 문서(ARCHITECTURE, 완료/미완료).
