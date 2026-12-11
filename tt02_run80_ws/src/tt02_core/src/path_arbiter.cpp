#include "tt02_core/path_arbiter.hpp"

namespace tt02 {
ArbiterResult PathArbiter::decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur, const std::optional<ActivePath>& cand,
                                  const PathMission* provider) {
  ArbiterResult r; r.next = cur;
  if (cand && path_ahead(*cand, c.pose) >= .40) { r.next = *cand; r.next.seq = ++seq_; r.ok = r.approved = true; }
  else if (provider) r.ok = provider->keep(c, plan, r.next);
  else r.ok = plan.path == PathRequest::Parking || plan.path == PathRequest::None;   // 개루프 조향 / 정지
  return r;
}
}  // namespace tt02
