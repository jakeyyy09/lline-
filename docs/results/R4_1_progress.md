# R4.1 진행 기록 (작업 중단 시 이어서 진행용)

기준: r4.0i ab59198. 브랜치 r4.1 (worktree scratchpad/r41).

## 설계 확정 (구현 기준)
- BoundaryMap (road_model.cpp): Y/D 선 world 좌표 개별 추적. 점별 t, odo, yaw, sigma(기준). 
  sigma(now) = sigma_ref + .02*|Δodo| + .05*|Δyaw|*r [가정]. sigma > .04 또는 나이 > road_max_age 점 제외.
  같은 종류 선 겹침 3점 이상, 횡차 중앙값 ≤ .04 → 같은 선: 겹침 구간 교체, 머리/꼬리는 겹침 끝 잔차로 평행 이동(재정합).
  (폐기) 현재 차체 안의 기억 노란 점 제외 -> 사용자 지시로 미적용: 차체 위치는 경계·장애물 제한을 지우지 않음.
  병합 시 기존 점 순서 유지(재정렬 없음), .10 m 미만 조각은 기존 선을 재구성하지 않음, 입력 꼭짓점 유지 + .02 m 보간.
- DrivableMask (매 주기 생성, 2 cm 격자): 
  지지 S = 모든 선 ±R(.52) 띠 / 장벽 H = 노란선, V = 흰 점선 너머 차로폭 가상 경계(다른 관측선이 .26 안에 있으면 생략) /
  그림자 SH = 노란선 바깥쪽(도로 반대편) R 띠 = Outside / 씨앗 = 현재 차체 + 사각지대(x≤.45, 차체 ±.05) / 
  Inside = 씨앗에서 (S∪B)\(H∪V∪SH) 4-연결 확장. Outside = H∪V∪SH, 나머지 Unknown.
  판정: 장벽 거리장 원 3개 사전판정 → 근처면 정밀 XY(차체 사각형 vs 장벽 선분, H는 inset - (σ-σ0), V는 0) + 표본점 라벨.
- S3 그림자: Region 판정 유지, mask 판정 병행 집계 (replay·시험).
- S4: 그림자 통과 시 Region 카메라 판정 → mask. area/Evidence/make_area/sides_ 제거.
- S5: lanes = LaneSlots(관측선 횡위치 중점), 만료 중 unconfirmed 안내 + 같은 mask 로 정상 탐색(v_block 제한), road_unconfirmed_kept 분기 제거.

## 진행 상태
- [x] S1 BoundaryMap
- [x] S2 DrivableMask (지지 = 선 옆 띠(끝 너머 없음, 한 셀 안쪽), 선 옆 R 너머 = Outside(kL), 노란선 외측띠 = 차단 BFS
      (다른 노란선 건너지 않음, 끝 연장은 차체에서 먼 끝만 .20 m), 방향 판정 ±.2 m 현, 붙은 조각은 패리티 제외)
- [x] S3 그림자 비교: 사용자 지시로 종료 (083931 1회 결과: 개선 전 허용 .671 -> 수정 후 .869, Region+도색 .826).
      남은 사례: 인식의 노란/흰 종류 뒤바뀜 조각(1622 s) = 인식 결함, 미수정(§7 기록 대상)
- [x] S4 교체: Region 카메라 판정 = mask, 통로(콘) 분기 유지. area/Evidence/RoadSide/make_area/sides_/EdgeTrack/edges 제거.
      도색 정밀 검사 = mask->paint (콘 통로만, 카메라 도로는 mask 판정에 포함). coordinate = 중심선 투영. road_eval 도구 삭제.
- [x] S5: lanes/d_left/d_right = lane_slots (자차 도로의 노란선 사이만). 만료 중 최신 안내선 + 같은 mask 로 정상 탐색(v_block),
      road_unconfirmed_kept 분기 제거. ObstacleMission/ConeMission 목표 도로 = 만료 시 unconfirmed.
- [x] 전체 ctest 13/13 (폐루프 포함) / 9로그 회귀 (an/reg tag f) / 결함 수정: 근접 끝단 반원 지원, 사각 띠 끝 행
- [x] 문서 docs/results/R4_1_road_model.md, VERSION R4.1, MANIFEST
- 실차·Jetson 미검증
