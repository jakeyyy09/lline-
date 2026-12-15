# R4.0i 도로 경계 유지·단일 경계 정의 통일

기준: R4.0h c34f5cb. 입력 로그: 083931(R4.0h 실차) 외 8개. 실차·Jetson 미검증.

## 변경 (083931 원인 A~E 대응)

| 구분 | 변경 | 파일 |
|---|---|---|
| A 경계 기억 | 좌우 외곽 track을 world 좌표 누적으로 변경. 새 관측은 겹치는 구간만 교체, 관측 밖 앞·뒤 점은 관측 주행거리(seen) 기준 road_max_m(1.0 m) 이내이며 카메라 창(x≥.45) 안일 때만 유지. 겹침 3점 이상, 횡편차 중앙값 ≤.04 m[가정]일 때만 병합, 아니면 교체 | local_scene.cpp, mission_api.hpp |
| B 흰 점선 | 외곽 확정 후 d_left/d_right를 실제 외곽점의 중심 기준 횡위치(중앙값)로 갱신하고 차로 후보를 같은 함수(lanes_between)로 재생성. 빈 쪽을 Inferred로 강제하던 처리와 lanes={0} 강제 제거 | local_scene.cpp |
| C 경계 정의 통일 | Region 단일 경계 허용 폭 = max(lane_width, d_left−d_right) (estimate와 동일). RoadFrame::coordinate 단일 경계 횡위치 = d_left/d_right | lattice.cpp |
| C 사각지대 | 차량이 차로 중앙이라는 가정 제거: 차축 위치 경계 = 첫 경계점의 중심선 기준 횡위치를 차량 횡위치로 옮긴 값. 첫 관측점보다 뒤(차량 x)인 모서리는 차축 경계~첫 관측점 보간으로 판정(앞쪽 사선 구간까지의 유클리드 거리 사용 안 함). 허용 폭은 현재 차체 점유 폭에서 관측 폭으로 보간 | lattice.cpp |
| D 검증 정책 통합 | camera verify 사유를 road_edge로 통일 → TrajectoryCache keep_noise_n 디바운스가 area에도 적용(R4.0h 회귀 수정) | lattice.cpp |
| E 도로 전환 | 확정 도로 만료(1→3 확장 등) 중 최신 차선 프레임(unconfirmed)으로 기존 경로를 기존 verify(3 cm 여유·도색·영역·추종)로 재검증, 통과 시 v_block 이하로 유지. 실패 시 기존대로 정지 | trajectory_planner.cpp |

변경 없음: State Lattice 탐색 구조, 속도·조향 제어, 안쪽선 추종, 원호 고정, 3 cm 안전 여유, LiDAR 점군 처리.

## 검증

### CTest 13/13 통과
신규: occluded_yellow_not_overwritten_by_short_view, occluded_yellow_dash_side_keeps_lanes_and_path(083931 형상), narrow_road_single_edge_no_detour(test_scene). R4.0h에서 앞 2개 FAIL.

### [폐루프] (sim_world: 가림(occlude)·차로 축소(narrow) 추가)
| 시나리오 | R4.0i | R4.0h |
|---|---|---|
| flare_occluded_left (1→3 확장 후 상자 2개가 좌측선 가림) | PASS, no_path 0, min_clear .148 | PASS, no_path 6 |
| shrink_after_avoid (회피 후 3→1 실제 축소) | PASS, min_clear .155 | PASS |
| flare_straight / short_entry / after_corner | PASS | PASS |

### [재생] 9개 로그 (개루프, 기록 자세 고정)
| 로그 | path_lost h→i | road_expired h→i | visibility_stop h→i | blocked_no_plan h→i | 미확정 유지 |
|---|---|---|---|---|---|
| 030443 | 0→0 | 0→0 | 2→2 | 0→0 | 0 |
| 044452 | 40→17 | 12→1 | 23→23 | 6→6 | 11 |
| 053800 | 286→295 | 5→9 | 13→13 | 28→6 | 3 |
| 054503 | 170→167 | 0→17 | 12→13 | 43→1 | 2 |
| 065614 | 27→4 | 6→6 | 28→28 | 0→0 | 0 |
| 074358 | 2→0 | 0→0 | 11→11 | 27→27 | 0 |
| 080314 | 21→24 | 0→0 | 0→0 | 5→5 | 0 |
| 083931 | 324→10 | 3→0 | 2→14 | 6→6 | 3 |
| 234411 | 214→217 | 0→0 | 20→21 | 8→2 | 0 |

- 083931 최종 정지(1633.6 이후 verify_area/no_corridor 고착) 해소. 1628.39 road_expired → road_unconfirmed_kept.
- 053800·054503 증가분: R4.0h에서 probe:no_corridor로 LANE 유지하던 시점에 R4.0i는 경로를 찾아 OBSTACLE 진입(기록보다 1.7~2.4 s 빠름). 이후 기록 자세가 LANE 주행이라 개루프 차이. 같은 시점 R4.0h도 probe no_corridor/verify_area.
- 083931 visibility_stop 2→14: 정지 해소 후 정차 구간 LiDAR 시야 제한(정지 상태 판정). 실제 통과 여부는 실차 확인 필요.

## 남은 문제
- Y 합류 진입 꺾임에서 단일 경계 유클리드 간격 일시 초과(083931 1622.7~1623.1, R4.0h에도 존재).
- 닫히는 차로(3→1) 쪽 차선 노이즈 시 LANE 모드 path_lost(합성 노이즈 시험, R4.0h도 실패) → 미수정.
- 053800/054503 조기 OBSTACLE 진입 후 프레임 불안정 시 정지 가능성(폐루프 미재현).
- 병합 횡편차 .04 m, 카메라 창 x≥.45 m [가정].
- Jetson 계획 시간, ROS2 실행, 실차 동작 미검증.
