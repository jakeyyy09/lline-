// PathArbiter (공통 플랫폼): 경로 담당 미션의 새 후보와 기존 확정 경로 중 하나를 단일 ActivePath 로 결정.
//  1) 새 후보 전방 잔여 < 0.40 m: 담당 미션 유지 규칙(keep)으로 기존 경로 유지, 아니면 경로 없음.
//  2) 같은 미션·같은 출처의 연속 계획 (원호 아님, 기존 경로가 equiv_age/equiv_m 이내):
//     a) 동등 후보 (근거리 공통구간 최대 차 <= equiv_tol): 기존 경로를 미션 검증(verify) 후 유지 -> 재계획 억제.
//     b) 같은 통로(최대 차 <= corridor_tol)인데 직접 전환 시 조향명령 곡률 점프 >= blend_dk 이고 미션이 연결 허용(blend_ok):
//        G2 연결 후보(g2_join) 중 미션 검증을 통과하고 점프를 blend_gain 이상 줄이는 경로를 승인.
//  3) 그 외(미션 전환·원호·다른 통로·연결 실패): 새 후보를 그대로 승인 (보간 안 함).
// 연결·유지 경로도 승인 후 매 제어주기 SafetySupervisor 의 같은 안전검사를 받는다 (안전검사 완화 없음).
#pragma once
#include "tt02_core/mission_api.hpp"

namespace tt02 {
struct ArbiterResult { ActivePath next; bool ok = false; bool approved = false; const char* how = "none";
  const char* reject = ""; double dev = kNaN; };   // reject: 신규 경로 거부 검사(verify/track), dev: 추종 rollout 최대 이탈 증가 [m]
class PathArbiter {
 public:
  ArbiterConfig cfg;
  ArbiterResult decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur, const std::optional<ActivePath>& cand,
                       const PathMission* provider);
 private:
  uint32_t seq_ = 0;
};
}  // namespace tt02
