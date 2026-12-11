// 속도 계획 (제어 스레드 50 Hz). 미션 상한 + 정지 목표(odo) + 경로 곡률 상한 + 안전 허용속도 -> 목표속도/제동.
// 제동은 (1) 정지 목표 도달 후 정지 유지, (2) 미션 정지 유지(hold), (3) 안전 정지 에서만.
#pragma once
#include <algorithm>
#include <cmath>
#include "tt02_core/mission.hpp"

namespace tt02 {
struct SpeedPlanOut { double target = 0; bool brake = false; const char* source = ""; double stop_rem = kNaN; };

class SpeedPlanner {
 public:
  double creep = .12, coast = .03, decel = .8;
  SpeedPlanOut update(const MissionPlan& p, double odo, double path_cap, double safety_v, bool safety_brake) {
    SpeedPlanOut o; o.target = p.v_cap; o.source = "mission";
    if (p.v_cap < 0) {   // 후진: 주차 단계만. 크기 = min(요청, 안전 허용). 정지 유지·안전 정지·허용 0 이면 제동 (PI 후진 분기 우회 금지)
      latched_ = false; track_odo_ = kNaN;
      double v = p.path == PathRequest::Parking ? std::min(-p.v_cap, safety_v) : 0.;
      o.target = -v; o.source = "parking_reverse";
      if (p.hold_brake || safety_brake || v <= 0) { o.target = 0; o.brake = true; o.source = safety_brake ? "safety_stop" : p.hold_brake ? "mission_hold" : "safety"; }
      return o;
    }
    auto lim = [&](double v, const char* s) { if (v < o.target) { o.target = v; o.source = s; } };
    if (p.stop.active && !p.stop.hold) {
      double rem = p.stop.stop_odo - odo; o.stop_rem = rem;
      if (!latched_ || std::abs(p.stop.stop_odo - latched_odo_) > .10) latched_ = false;
      // 같은 정지 목표 접근 중에는 목표속도 단조 감소 (관측 잡음으로 인한 재가속·움찔 방지). 목표가 0.10 m 이상 바뀌면 초기화
      if (!std::isfinite(track_odo_) || std::abs(p.stop.stop_odo - track_odo_) > .10) { track_odo_ = p.stop.stop_odo; mono_v_ = 1e9; }
      if (rem <= coast) { latched_ = true; latched_odo_ = p.stop.stop_odo; }
      if (latched_) { lim(0, "stop_reached"); o.brake = true; }
      else { mono_v_ = std::min(mono_v_, stop_profile(rem, p.stop.approach_cap, creep, coast, decel)); lim(mono_v_, "stop_profile"); }
    } else if (p.stop.active && p.stop.hold) { lim(0, "stop_hold"); o.brake = true; }
    else { latched_ = false; track_odo_ = kNaN; }
    if (p.hold_brake) { lim(0, "mission_hold"); o.brake = true; }
    if (o.target > 0) lim(path_cap, "path_curvature");
    if (o.target > 0) lim(safety_v, "safety");
    if (safety_brake) { o.target = 0; o.brake = true; o.source = "safety_stop"; }
    return o;
  }
 private:
  bool latched_ = false; double latched_odo_ = kNaN, track_odo_ = kNaN, mono_v_ = 1e9;
};
}  // namespace tt02
