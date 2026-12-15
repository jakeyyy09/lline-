#pragma once
#include <string>
#include <vector>
#include <memory>
#include "tt02_core/road_model.hpp"
#include "tt02_core/tracking.hpp"

namespace tt02 {
struct RoadFrame {                      // 계획 시점 차량좌표
  Polyline center;                      // 기준 차로 중심선 (차량 뒤 ~ 앞 2.5 m 이상)
  std::vector<double> lanes;            // 차로 중심 횡위치 (center 기준, +좌)
  double d_left = .26, d_right = -.26;  // 차로 구성 범위 (LaneSlots). 실제 경계는 mask 에서 검사
  double lane_width = .52;
  int edge_left = -1, edge_right = -1;  // (R3.1h) 경계 근거: 1 노란선 관측, 0 흰 점선 관측(너머 차로), -1 미관측
  double goal =
      kNaN;  // (R3.1h) 목표 차로 중심 횡위치 (NaN: 목표 없음). w_stay 기준 + 종단 목표 영역(차로 안 차체 통과 범위)
  // (R4.1) 도로 영역: camera = 경계 지도 격자(mask) 판정, 아니면 미션 통로(center ± d_left/d_right, 예: 콘)
  bool camera = false;
  Projection coordinate(Vec2 q) const { return project_road(center, q); }
  bool goal_hard = false;  // (R3.1h) 종단이 목표 영역 안인 경로만 허용 (확인된 섬이 있을 때: 반대 방향 진입 금지)
  // (R4.1) 경계 증거 지도의 계획 시점 스냅샷과 이번 주기 주행 가능 격자 (차로 구성·안내선과 독립)
  std::vector<BoundaryLine> lines;
  std::shared_ptr<const DrivableMask> mask;
};

struct AvoidConfig {
  double horizon = 2.6, ds = .20;
  int beam = 32, finalists = 8;
  double margin = .03, edge_margin = .02, soft = .12;
  double w_lane = 4, w_stay = .6, w_soft = 60, w_prev = 3, w_end = 10;
  // TrajectoryCache 기존 경로 우선 유지 판정 [가정]
  double keep_ahead = 1.4;    // 남은 경로가 이 이상이면 유지 후보 [m] (미만이면 재계획)
  double keep_clear = .10;    // 유지 경로의 최신 스캔 최소 이격 하한 [m] (미만이면 즉시 재계획)
  double keep_end_tol = .12;  // 경로 끝과 가장 가까운 차로 중심 횡차 상한 [m]
  int keep_noise_n = 2;       // 도로 경계·끝 정렬 위반이 연속 차선 프레임 수 이상일 때만 재계획 (차선 잡음 억제)
};

struct AvoidPlan {
  bool ok = false;
  std::string reason, detail; // reason remains stable; detail: failing layer and rejected candidates
  Polyline path;             // 계획 시점 차량좌표
  std::vector<double> s, d;  // 도로좌표 결정점
  double cost = 0, min_clear = 0;
  double speed = 0;
  int expanded = 0, checked = 0;
  int lane = 0;  // 종단 차로 index (lanes 기준)
  // (R3.1h) 목표 상태: 0 목표 없음, 1 선택 경로 종단이 목표 영역, 2 목표 영역 종단 경로가 있으나 비용상 미선택,
  //   3 계획 거리 안에서 목표 영역 종단 경로 없음 (탐색한 궤적로 판정, 고정 거리 가정 없음)
  int goal_state = 0;
};

class LatticeSearch {
 public:
  AvoidConfig cfg;
  Footprint fp;
  SteerModel sm;
  // pts: 장애물 점(계획 시점 차량좌표). prev_d: 이전 계획을 현재 도로좌표로 옮긴 (s,d) (없으면 빈 벡터)
  AvoidPlan plan(const RoadFrame& road, const Polyline& pts, double k0, double speed, const std::vector<Vec2>& prev_sd,
                 double limit = .30, const Polyline* lines = nullptr, double previous_cmd = kNaN,
                 const Polyline* prev_xy = nullptr) const;
  // Diagnostic entry for explicitly requested XY exploration. The regular
  // planner calls it only after a failed nominal plan and strong lane evidence.
  AvoidPlan plan_free_xy(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                 const std::vector<Vec2>& prev_sd, double limit = .30,
                 const Polyline* lines = nullptr, double previous_cmd = kNaN,
                 const Polyline* prev_xy = nullptr) const;
  // 현재 차로 전방 점유 여부 (회피 필요 판단)
  static bool lane_blocked(const RoadFrame& road, const Polyline& pts, double lane_d, double s_ahead, double half_w,
                           double* s_first = nullptr);
  // 경로 검증: 실제 추종 rollout + 점유(차체 영역) + 도로 경계 (road.center 가 없으면 도로 경계 검사 생략: 갈림길 경로)
  //   lines: (R3.1h) 섬 경계 노란선 기억 = 도로 경계선 -> 아래 도로 경계 검사와 같은 허용(차체 외곽 edge_margin+.01
  //   까지). pts(물체)는 기존 여유(cfg.margin) 그대로
  bool verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed, double dist,
              double* min_clear, std::string* why, const Polyline* lines = nullptr, bool lattice = false,
              double target = kNaN, double* confirmed_prefix = nullptr) const;
  // (R3.1h) 공통 제약 차체 영역 자유 거리: 물체 점 = margin, 경계선 점(lines) = 차체 외곽을 line_in 만큼 줄인 영역 접촉
  // 금지 (도로 경계 검사와 같은 허용)
  static double cons_free(const std::vector<Pose2>& poses, const Polyline& obs, const Polyline* lines,
                          const Footprint& fp, double margin, double line_in);
  double supported(const RoadFrame&, const std::vector<Pose2>&) const;
  double edge_free(const RoadFrame&, const std::vector<Pose2>&, bool paint_contact = true) const;
  double line_in() const { return cfg.edge_margin + .01; }
  // 단일 자세 영역 판정 (계획·검증과 같은 판정기). 시험·비교용
  Coverage coverage(const RoadFrame&, const Pose2&, double inset) const;
 private:
  AvoidPlan plan_impl(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                 const std::vector<Vec2>& prev_sd, double limit, const Polyline* lines,
                 double previous_cmd, const Polyline* prev_xy, const TrackLayout* layout) const;
};
}  // namespace tt02
