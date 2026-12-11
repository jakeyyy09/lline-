// Run80 통과공간(free-corridor) 회피 계획기 — Run78A lattice(local58, 차로 목표 고정 후보 65개) 대체.
// 도로 중심선 기준 (s,d) 좌표에서 점유(LiDAR+카메라 점)를 차체 footprint 로 팽창 ->
// 횡위치 격자 동적계획(상태 = 횡위치 d, 기울기 dd/ds)으로 곡률·기울기 한계 안에서 최소비용 경로 선택.
// - 차로 경계가 아닌 실제 빈 공간을 통과 (두 장애물 사이 틈 포함), 여러 장애물 동시 고려
// - 종단 2구간 기울기 0 강제 -> 회피 후 도로와 평행 정렬
// - 이전 경로 횡위치에 비용 -> 불필요한 재생성/진동 방지
// - 최종 경로는 실제 추종 법칙 rollout + footprint 점유 검사로 검증, 실패 시 경로 없음(정지)
#pragma once
#include <string>
#include <vector>
#include "tt02_core/tracking.hpp"

namespace tt02 {
struct RoadFrame {                 // 계획 시점 차량좌표
  Polyline center;                 // 기준 차로 중심선 (차량 뒤 ~ 앞 2.5 m 이상)
  std::vector<double> lanes;       // 차로 중심 횡위치 (center 기준, +좌)
  double d_left = .26, d_right = -.26;   // 주행 가능 경계 (차선 도색 위치)
  double lane_width = .52;
};

struct AvoidConfig {
  double horizon = 2.6, ds = .20, dd = .015;
  double max_slope = .50;          // |dd/ds| (≈26.6°)
  int max_dslope_cells = 2;        // 구간당 기울기 변화 (곡률 ≤ 2*dd/ds^2 = 0.75 1/m)
  double margin = .05;             // 차체 외곽(half/front/rear)은 CorridorPlanner::fp (DriveConfig.fp 단일 출처)
  double edge_margin = .02;        // 차체 측면 ~ 도로 경계선 여유
  double soft = .12;               // 추가 여유(비용)
  double w_lane = 4, w_stay = .6, w_soft = 60, w_prev = 3, w_slope = .4, w_curv = .8, w_end = 10;
  double tail = .40;               // 종단 직선 연장
  // CorridorPath 기존 경로 우선 유지 판정 [가정]
  double keep_ahead = 1.4;         // 남은 경로가 이 이상이면 유지 후보 [m] (미만이면 재계획)
  double keep_clear = .10;         // 유지 경로의 최신 스캔 최소 이격 하한 [m] (미만이면 즉시 재계획)
  double keep_end_tol = .12;       // 경로 끝과 가장 가까운 차로 중심 횡차 상한 [m]
  int keep_noise_n = 2;            // 도로 경계·끝 정렬 위반이 연속 차선 프레임 수 이상일 때만 재계획 (차선 잡음 억제)
};

struct AvoidPlan {
  bool ok = false; std::string reason;
  Polyline path;                   // 계획 시점 차량좌표
  std::vector<double> s, d;        // 도로좌표 결정점
  double cost = 0, min_clear = 0;
  int lane = 0;                    // 종단 차로 index (lanes 기준)
};

class CorridorPlanner {
 public:
  AvoidConfig cfg; Footprint fp; SteerModel sm;
  // pts: 장애물 점(계획 시점 차량좌표). prev_d: 이전 계획을 현재 도로좌표로 옮긴 (s,d) (없으면 빈 벡터)
  // pref_lane (R3.1c): 유지 비용(w_stay) 기준 차로 횡위치. NaN 이면 현재 점유 차로 (기존). 장애물 회피 후 원래 차로 복귀 선호용 (강제 아님)
  AvoidPlan plan(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                 const std::vector<Vec2>& prev_sd, double pref_lane = kNaN) const;
  // 현재 차로 전방 점유 여부 (회피 필요 판단)
  static bool lane_blocked(const RoadFrame& road, const Polyline& pts, double lane_d, double s_ahead, double half_w,
                           double* s_first = nullptr);
  // 실제 추종 중인 경로(현재 차량좌표) 전방 점유: 경로 위 거리 .05~s_ahead, 경로선까지 최단거리 <= half_w (R3.1)
  static bool path_blocked(const Polyline& path, const Polyline& pts, double s_ahead, double half_w, double* s_first = nullptr);
  // 경로 검증: 실제 추종 rollout + 점유 + 도로 경계
  bool verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed, double dist,
              double* min_clear, std::string* why) const;
};
}  // namespace tt02
