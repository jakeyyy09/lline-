// 갈림길 판단 보조 (Run78A 이식): V(갈림) 확인과 A/B 방향 판단은 BranchMission 에서 분리해 사용.
//  - dash_pair   : road45.observe_goal 의 흰 점선쌍(3차로 직선 도로) 판정 -> V 관측 거부 (lane_bev_node multi74)
//  - obstacle_scene: guard74.obstacle_scene (카메라 obstacle 강한 관측 -> V 해석 거부. 차로 변경 승인 근거는 아님)
//  - obstacle_match: fusion40.match_clusters (카메라 obstacle 지면점과 LiDAR 군집의 유일 매칭; 모호·표지판 경합은 미승인)
#pragma once
#include <vector>
#include "tt02_core/lane.hpp"
#include "tt02_core/mission.hpp"

namespace tt02 {
// 'D' 선 2개가 평행(9° 이내)·간격 = 차로폭 ±.09 m (TLS 직선 적합, 85% 잔차 .028 m, 최대 .065 m, 길이 .32 m 이상)
bool dash_pair(const std::vector<ObservedLine>& lines, double lane_width);
// (R3.1d) 점선쌍 사이 V 꼭짓점: dash_pair 와 같은 점선쌍이 있고, 노란 관측선의 최소 x 점(V 꼭짓점)이 fork_x ±.10 m 이며
//   그 횡위치가 두 점선 사이(각 점선에서 .05 m 이상 안쪽) -> 3차로 중앙 차로가 갈리는 실제 갈림길 (점선쌍 V 거부 예외)
//   tip_seen: fork_x ±.10 m 에 노란선 최소 x 점(꼭짓점)이 관측됐는지
bool apex_between_dash_pair(const std::vector<ObservedLine>& lines, double lane_width, double fork_x, bool* tip_seen = nullptr);
// conf >= .65, .31 < x <= 2.8, |y| <= 1.45, 최근 max_age 이내 obstacle 이 2개 이상(.16 m 이상 떨어짐) 또는 1개가 x < 1.25 & |y| < .65
bool obstacle_scene(const std::vector<Detection>& dets, double now, double max_age);
struct ObstacleMatch { int matched = 0, clusters = 0; Polyline centers, points; };   // matched: obstacle 로만 매칭된 군집 수, points: 그 군집들의 점 (R3.1d)
// pts: 스캔 순서 점 (같은 시각 차량좌표). 연속 간격 > link 로 군집 분할(끝-처음 연결). 매칭: |dx| <= .45, |dy| <= .35, 점 2개 이상 군집,
// 1·2순위 점수 차 < .18 이면 모호(미승인). 표지판(A_way/B_way 등)이 같은 군집과 겹치면 미승인.
ObstacleMatch obstacle_match(const Polyline& pts, const std::vector<Detection>& dets, double link, double obstacle_conf, double sign_conf = .50);
}  // namespace tt02
