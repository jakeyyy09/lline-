#pragma once
#include "tt02_core/mission_api.hpp"

namespace tt02 {
class TrajectoryCache {
 public:
  LatticeSearch planner;
  SafetyConfig safety;  // same braking model as execution
  bool ok = true;
  RoadFrame rf;    // rf: 이번 주기 계획 기준 도로 (verify 공용)
  Polyline extra;  // (R3.1h) LiDAR 외 공통 제약 점 (현재 차량좌표: 섬 경계 기억). 계획·유지·검증 모두 적용
  double speed = kInf;
  int goal_state = 0;  // (R3.1h) 직전 새 계획의 목표 상태 (AvoidPlan::goal_state)
  void reset() {
    ok = true;
    rf = RoadFrame{};
    edge_n_ = end_n_ = 0;
    extra.clear();
    goal_state = 0;
    goal_odo_ = -1e18;
  }
  // 기존 확정 경로 우선: 남은 전체 구간을 최신 스캔으로 검증(충돌·추종 실패·근접 이격은 즉시 재계획, 도로 경계·끝
  // 정렬은 연속 프레임 확인)해 유지 가능하면 재계획 없이 유지(ok, nullopt). 아니면 기존 LatticeSearch 로 새 경로 생성
  // -> world 경로 반환. 새 경로 실패 시 기존 확정 경로를 최신 스캔으로 재검증(ok)
  std::optional<Polyline> step(const RoadFrame& road, const PlanContext& c, PathSource src, std::string* reason,
                               double limit = .30, const AvoidPlan* prepared = nullptr);
  const char* last = "";  // 직전 판정 (기록용): kept / replan_* / new / fail
 private:
  int edge_n_ = 0, end_n_ = 0;  // 도로 경계·끝 정렬 위반 연속 차선 프레임 수
  double goal_odo_ = -1e18;     // (R3.1h) 직전 목표 도달 불가 계획 주행거리
};

struct TrajectoryResult {
  ActivePath next;
  bool ok = false;
  bool approved = false;
  const char* how = "none";
  const char* reject = "";
  double dev = kNaN;
};  // reject: 신규 경로 거부 검사(verify/track), dev: 추종 rollout 최대 이탈 증가 [m]
class TrajectoryPlanner {
 public:
  explicit TrajectoryPlanner(const DriveConfig& config = {});
  ContinuityConfig cfg;
  void reset();
  bool preview(const PlanContext&, const RoadFrame&, const Polyline& lines, std::string& reason);
  int goal_state() const { return cache_.goal_state; }
  TrajectoryResult plan(const PlanContext&, MissionPlan&, PlanTelemetry&, PathMission*);
  void limit_execution(const PlanContext&, const ActivePath&, MissionPlan&);
  bool preview_branch(const PlanContext&, const Polyline& reference, const Polyline& island, double* blocked);
  static std::optional<Polyline> connect(const DriveConfig& config, const Polyline& island, const PlanContext& c,
                                         Polyline ref, const Polyline* pts, double* s_first);

  TrajectoryResult decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur,
                          const std::optional<ActivePath>& cand, const PathMission* provider);

 private:
  DriveConfig config_;
  TrajectoryCache cache_;
  PathSource source_ = PathSource::None;
  std::optional<AvoidPlan> prepared_;
  double branch_t_ = kNaN, branch_block_ = kNaN;
  std::optional<Polyline> branch_link_;
  double prepared_t_ = kNaN;
  double last_blind_scan_ = -kInf;
  uint32_t seq_ = 0;
};
}  // namespace tt02
