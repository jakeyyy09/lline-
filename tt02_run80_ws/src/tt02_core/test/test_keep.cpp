// R3-6 결함 시험: TrajectoryCache 기존 경로 우선 유지 + TrajectoryPlanner 신규 경로 승인 검증. 합성 입력, 모터 미사용.
//  - 유지: 기존 경로가 안전·잔여 충분·경계/끝 정렬 정상이면 격자 재계획 없이 유지
//  - 즉시 재계획: 기존 경로 위 장애물(충돌), 근접 이격(< keep_clear)
//  - 차선 잡음: 도로 경계·끝 정렬 위반 1프레임은 유지, 연속 2프레임이면 재계획
//  - 신규 경로: 추종 불가(곡률 한계 초과) / 미션 검증 실패 -> 승인하지 않음 (기존 유효 경로 유지, 없으면 정지)
#include <cstdio>
#include <cstring>
#include <functional>
#include "tt02_core/missions.hpp"
#include "tt02_core/trajectory_planner.hpp"
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const char* detail = "") { std::printf("%-46s %s %s\n", name, ok ? "PASS" : "FAIL", detail); fails += !ok; }

static RoadFrame road(double d_left = .78, std::vector<double> lanes = {0., .52}) {
  RoadFrame r; for (double x = -.5; x <= 4.0; x += .05) r.center.push_back({x, 0}); r.lanes = lanes; r.d_left = d_left; r.d_right = -.26; return r;
}
static Polyline lane_change(double y1 = .52) {   // (0,0) -> 좌측 차로 (x 0.4~1.4 에서 완만히 이동) -> x 3.4
  Polyline p; for (double x = -.2; x <= 3.4; x += .05) { double u = clip((x - .4) / 1.0, 0., 1.); p.push_back({x, y1 * (3 * u * u - 2 * u * u * u)}); } return p;
}
static Polyline box_pts(double cx, double cy, double h = .075) {
  Polyline p; for (double t = -h; t <= h + 1e-9; t += .01) { p.push_back({cx - h, cy + t}); p.push_back({cx + h, cy + t}); p.push_back({cx + t, cy - h}); p.push_back({cx + t, cy + h}); } return p;
}
struct Ctx {
  PlanContext c; ActivePath prev; Polyline pts; LaneFrame lf;
  Ctx() { c.t = 1.0; c.speed = .3; c.pose = {0, 0, 0}; prev.world = lane_change(); prev.source = PathSource::Avoid; prev.stamp = .9; prev.seq = 1;
          pts = box_pts(1.8, 0.); c.pts = &pts; c.active = &prev; c.new_lane = &lf; }
};

struct Stub : PathMission {
  std::function<bool(const Polyline&)> ver = [](const Polyline&) { return true; }; bool kp = true;
  const char* name() const override { return "STUB"; }
  void reset() override {}
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override { return {}; }
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override { return kp && cur.world.size() > 1; }
  bool verify(const PlanContext&, const MissionPlan&, const Polyline& l) const override { return ver(l); }
};

int main() {
  {  // K1: 안전·잔여 충분·정렬 정상 -> 격자 재계획 없이 기존 경로 유지
    Ctx x; TrajectoryCache cp; std::string why;
    auto r = cp.step(road(), x.c, PathSource::Avoid, &why);
    char b[96]; std::snprintf(b, sizeof b, "new_path=%d ok=%d reason=%s", int(r.has_value()), int(cp.ok), why.c_str());
    check("K1_safe_existing_path_kept_without_replan", !r.has_value() && cp.ok, b);
  }
  {  // K2: 기존 경로 위(좌측 차로 x=2.2)에 장애물 -> 같은 주기에 재계획 (유지 금지)
    Ctx x; Polyline more = box_pts(2.2, .52); x.pts.insert(x.pts.end(), more.begin(), more.end());
    TrajectoryCache cp; std::string why; auto r = cp.step(road(), x.c, PathSource::Avoid, &why);
    bool kept = !r.has_value() && cp.ok && why == "kept";
    char b[96]; std::snprintf(b, sizeof b, "new_path=%d ok=%d reason=%s", int(r.has_value()), int(cp.ok), why.c_str());
    check("K2_obstacle_on_kept_path_replans_immediately", !kept, b);
  }
  {  // K3: 기존 경로 근접(차체 측면 .06 m) 장애물 -> 즉시 재계획 (keep_clear .10)
    Ctx x; Polyline more = box_pts(2.4, .52 - .09 - .06 - .075); x.pts.insert(x.pts.end(), more.begin(), more.end());
    TrajectoryCache cp; std::string why; auto r = cp.step(road(), x.c, PathSource::Avoid, &why);
    bool kept = !r.has_value() && cp.ok && why == "kept";
    char b[96]; std::snprintf(b, sizeof b, "new_path=%d reason=%s", int(r.has_value()), why.c_str());
    check("K3_close_obstacle_replans_immediately", !kept, b);
  }
  {  // K4: 차선 잡음으로 도로 경계 1프레임 위반 -> 유지, 연속 2프레임 -> 재계획
    Ctx x; TrajectoryCache cp; std::string w1, w2, w3;
    cp.step(road(), x.c, PathSource::Avoid, &w1);
    auto r2 = cp.step(road(.55), x.c, PathSource::Avoid, &w2);
    auto r3 = cp.step(road(.55), x.c, PathSource::Avoid, &w3);
    char b[128]; std::snprintf(b, sizeof b, "frame1=%s noisy1=%s(new=%d) noisy2=%s(new=%d)", w1.c_str(), w2.c_str(), int(r2.has_value()), w3.c_str(), int(r3.has_value()));
    check("K4_single_noisy_edge_frame_keeps_path", !r2.has_value() && w2 == "kept", b);
    check("K4_consecutive_edge_violation_replans", !(w3 == "kept"), b);
  }
  {  // K5: 차로 중심 추정 이동(끝 정렬 .22 m 어긋남) 1프레임 유지, 연속 2프레임 재계획
    Ctx x; TrajectoryCache cp; std::string w1, w2;
    cp.step(road(.78, {0., .30}), x.c, PathSource::Avoid, &w1);
    cp.step(road(.78, {0., .30}), x.c, PathSource::Avoid, &w2);
    char b[96]; std::snprintf(b, sizeof b, "noisy1=%s noisy2=%s", w1.c_str(), w2.c_str());
    check("K5_end_misalignment_debounced_then_replans", w1 == "kept" && w2 != "kept", b);
  }
  {  // K6: 잔여 경로 부족(< keep_ahead) -> 재계획
    Ctx x; x.c.pose = {2.4, .52, 0}; TrajectoryCache cp; std::string why;
    RoadFrame rf = road(); for (auto& q : rf.center) { q.x -= 2.4; q.y -= .52; }   // 현재 차량좌표 (차량은 좌측 차로 x=2.4)
    x.pts.clear();
    cp.step(rf, x.c, PathSource::Avoid, &why);
    check("K6_short_remaining_path_replans", why != "kept", why.c_str());
  }
  // ---------------- TrajectoryPlanner 신규 경로 승인 검증 ----------------
  PlanContext c; c.t = 1.0; c.speed = .3; c.pose = {0, 0, 0}; MissionPlan plan; plan.v_cap = .3;
  auto straight = [] { Polyline p; for (double x = -.2; x <= 3.0; x += .05) p.push_back({x, 0}); return p; };
  auto sharp = [] { Polyline p; for (double x = -.2; x <= .3; x += .05) p.push_back({x, 0});   // 반경 0.3 m 좌 90° (곡률 3.3 > 한계 1.0)
                    for (double a = .05; a <= kPi / 2; a += .05) p.push_back({.3 + .3 * std::sin(a), .3 - .3 * std::cos(a)});
                    for (double y = .35; y <= 2.0; y += .05) p.push_back({.6, y}); return p; };
  {  // A1: 기존 경로 없음 + 추종 불가 신규 후보 -> 승인 금지, 정지
    TrajectoryPlanner ar; Stub st; ActivePath cur; ActivePath cand; cand.world = sharp(); cand.source = PathSource::Avoid; cand.stamp = 1.0;
    TrajectoryResult r = ar.decide(c, plan, cur, cand, &st);
    check("A1_untrackable_new_path_rejected_stop", !r.ok && !r.approved, r.how);
  }
  {  // A2: 신규 후보가 미션 검증(충돌·경계) 실패, 기존 경로 유효 -> 기존 유지
    TrajectoryPlanner ar; Stub st; st.ver = [](const Polyline& l) { return std::abs(l.back().y) < .3; };   // 기존(직선) 통과, 신규(좌측) 실패
    ActivePath cur; cur.world = straight(); cur.source = PathSource::Lane; cur.stamp = 0.2; cur.seq = 5;
    ActivePath cand; cand.world = lane_change(); cand.source = PathSource::Avoid; cand.stamp = 1.0;
    TrajectoryResult r = ar.decide(c, plan, cur, cand, &st);
    char b[96]; std::snprintf(b, sizeof b, "how=%s ok=%d seq=%u", r.how, int(r.ok), r.next.seq);
    check("A2_unverified_new_path_keeps_valid_current", r.ok && !r.approved && r.next.seq == 5, b);
    st.kp = false; r = ar.decide(c, plan, cur, cand, &st);
    check("A2_unverified_new_path_no_valid_current_stops", !r.ok, r.how);
  }
  {  // A3: 정상 신규 후보 -> 승인
    TrajectoryPlanner ar; Stub st; ActivePath cur; ActivePath cand; cand.world = lane_change(); cand.source = PathSource::Avoid; cand.stamp = 1.0;
    TrajectoryResult r = ar.decide(c, plan, cur, cand, &st);
    check("A3_valid_new_path_approved", r.ok && r.approved, r.how);
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
