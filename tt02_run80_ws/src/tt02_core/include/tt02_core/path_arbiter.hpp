// PathArbiter (공통 플랫폼): 경로 요청 담당 미션의 새 후보와 기존 확정 경로 중 하나를 단일 ActivePath 로 결정.
// 새 후보는 전방 잔여 0.40 m 이상일 때 승인, 아니면 담당 미션의 유지 규칙(keep)으로 기존 경로 유지, 둘 다 아니면 경로 없음.
#pragma once
#include "tt02_core/mission_api.hpp"

namespace tt02 {
struct ArbiterResult { ActivePath next; bool ok = false; bool approved = false; };
class PathArbiter {
 public:
  ArbiterResult decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur, const std::optional<ActivePath>& cand,
                       const PathMission* provider);
 private:
  uint32_t seq_ = 0;
};
}  // namespace tt02
