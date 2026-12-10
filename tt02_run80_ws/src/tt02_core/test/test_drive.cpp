// DriveCore 폐루프 통합 시험 (합성). 각 시나리오의 판정 기준은 출력에 명시.
#include <cstring>
#include "sim_world.hpp"
using namespace sim;

static DriveConfig base() { DriveConfig c; c.mission.start_state = "WAIT_START"; c.mission.v_cruise = .5; return c; }
static int fails = 0;
static void report(const char* name, bool ok, const Metrics& m, const char* extra = "") {
  std::printf("%-26s %s | reached=%d collided=%d offroad=%d min_clear=%.3f lat_err p95=%.3f max=%.3f brakes=%d plan_ms p50=%.2f p95=%.2f max=%.2f t=%.1f mode=%s %s\n",
              name, ok ? "PASS" : "FAIL", m.reached, m.collided, m.offroad, m.min_clear, pct(m.lat_err, .95), pct(m.lat_err, 1.), m.brakes,
              pct(m.plan_ms, .5), pct(m.plan_ms, .95), pct(m.plan_ms, 1.), m.t_end, m.last_mode.c_str(), extra);
  fails += !ok;
}

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  auto want = [&](const char* n) { return !only || !std::strcmp(only, n); };
  Options vo; vo.verbose = only != nullptr;
  // --- A. 직선 차로 추종
  if (want("lane_straight")) { Road r; r.build({{15, 0}}); Options o = vo; o.s_end = 12; auto m = run(r, base(), o);
    report("lane_straight", m.reached && !m.offroad && pct(m.lat_err, 1.) < .05 && m.brakes == 0, m); }
  // --- B. 90° 코너 (중심선 반경 1.2 m), 좌/우, 안쪽선 가림, S자
  for (int dir : {1, -1}) for (int hide = 0; hide < 2; ++hide) {
    char n[64]; std::snprintf(n, sizeof n, "corner_%s%s", dir > 0 ? "left" : "right", hide ? "_inner_hidden" : "");
    if (!want(n)) continue;
    Road r; r.build({{6, 0}, {1.2 * kPi / 2, dir / 1.2}, {6, 0}}); Options o = vo; o.s_end = 6 + 1.885 + 4;
    if (hide) { o.inner_hide_s0 = 6.0 + .5; o.inner_hide_s1 = 6.0 + 1.2; }   // 코너 진입 후 0.7 m 구간 관측 없음
    auto m = run(r, base(), o);
    char e[96]; std::snprintf(e, sizeof e, "arc_ticks=%d hold_ticks=%d (기준: 이탈 없음, 횡오차 max<0.17 m)", m.arc_ticks, m.hold_ticks);
    report(n, m.reached && !m.offroad && pct(m.lat_err, 1.) < .17 && m.arc_ticks > 0, m, e);
  }
  if (want("s_curve")) { Road r; r.build({{5, 0}, {1.2 * kPi / 2, 1 / 1.2}, {1.5, 0}, {1.2 * kPi / 2, -1 / 1.2}, {6, 0}}); Options o = vo; o.s_end = 5 + 1.885 * 2 + 1.5 + 4;
    auto m = run(r, base(), o); report("s_curve", m.reached && !m.offroad && pct(m.lat_err, 1.) < .17, m); }
  // --- C. 장애물 회피
  struct AS { const char* n; std::vector<Box> b; double y0; bool pass; };
  std::vector<AS> av = {
    {"avoid_single", {{4.0, 0, .15, .15}}, 0, true},
    {"avoid_run78a_like", {{4.19, -.21, .15, .15}, {5.4, 0, .15, .33}, {5.1, -.85, .15, .27}}, 0, true},
    {"avoid_staggered", {{4.0, 0, .15, .2}, {5.8, -.52, .15, .2}, {7.6, .52, .15, .2}}, 0, true},
    {"avoid_all_blocked", {{4.0, .52, .15, .45}, {4.0, 0, .15, .45}, {4.0, -.52, .15, .45}}, 0, false},
  };
  for (auto& a : av) {
    if (!want(a.n)) continue;
    Road r; r.build({{16, 0}}); Options o = vo; o.boxes = a.b; o.s_end = 13; o.t_max = 45;
    auto m = run(r, base(), o);
    Projection pe = r.proj({m.end.x, m.end.y}); double bd = kInf; for (double l : r.lanes) bd = std::min(bd, std::abs(pe.lateral - l));
    bool aligned = bd < .05 && std::abs(wrap(m.end.yaw)) < .06;
    bool ok = a.pass ? (m.reached && !m.collided && !m.offroad && aligned) : (!m.collided && !m.reached && m.stopped_t > 0);
    char e[96]; std::snprintf(e, sizeof e, "end_d=%.3f yaw=%.1fdeg aligned=%d", pe.lateral, m.end.yaw * 180 / kPi, aligned);
    report(a.n, ok, m, e);
  }
  // --- D. 횡단보도 정지 (DriveCore 경유)
  if (want("crosswalk")) {
    Road r; r.build({{20, 0}}); Options o = vo; o.crosswalk_s = 9.0; o.s_end = 16; o.t_max = 45;
    o.coast_brake = o.coast_neutral = .12 * .12 / (2 * .03);   // coast_m 일치 가정
    double gap = kNaN; int stops = 0; bool was_moving = false; Footprint fp;
    auto m = run(r, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
      if (c.speed > .03) was_moving = true;
      if (was_moving && c.speed < .003 && (p.stop_mode == "STOPPING" || p.stop_mode == "CHECK") && !std::isfinite(gap)) { gap = r.proj({pose.x, pose.y}).station + fp.front; gap = 9.0 - gap; }
      if (was_moving && c.speed < .003) { ++stops; was_moving = false; }
    });
    char e[96]; std::snprintf(e, sizeof e, "bumper_gap=%.3f m (목표 0.05) stops=%d", gap, stops);
    report("crosswalk", std::isfinite(gap) && gap > .03 && gap < .07 && m.reached && m.brakes <= 1 && stops == 1, m, e);
  }
  // --- E. 이상 상황
  struct FS { const char* n; std::function<void(Options&)> set; bool expect_stop; };
  std::vector<FS> fs = {
    {"fault_scan_drop", [](Options& o) { o.scan_drop = true; o.scan_drop_t = 4.0; }, true},
    {"fault_motion_drop", [](Options& o) { o.motion_drop = true; o.motion_drop_t = 4.0; }, true},
    {"fault_lane_gap_0.4s", [](Options& o) { o.lane_drop_t0 = 4.0; o.lane_drop_t1 = 4.4; }, false},
    {"fault_lane_lost_3s", [](Options& o) { o.lane_drop_t0 = 4.0; o.lane_drop_t1 = 30; }, true},
    {"fault_popup_obstacle", [](Options& o) { o.popup_t = 4.0; o.popup = {0, 0, .15, .6}; }, true},
  };
  for (auto& f : fs) {
    if (!want(f.n)) continue;
    Road r; r.build({{20, 0}}); Options o = vo; o.s_end = 14; o.t_max = 30; f.set(o);
    if (o.popup_t > 0) { o.popup.cx = 1e9; }
    // popup: 4 s 시점 차량 전방 0.75 m 에 생성 (위치는 hook 대신 사전 계산: 속도 0.5 m/s 가정 -> 실제 위치로 보정)
    Metrics m;
    if (o.popup_t > 0) {
      // 1회 사전 실행으로 4 s 시점 위치 획득
      Options o0 = o; o0.popup_t = -1; o0.t_max = 4.0; auto m0 = run(r, base(), o0);
      o.popup.cx = m0.end.x + .31 + .45 + .075; o.popup.cy = m0.end.y;
    }
    m = run(r, base(), o);
    double moved_after = 0; (void)moved_after;
    bool ok = f.expect_stop ? (!m.collided && !m.reached && m.stopped_t > 0) : (m.reached && !m.collided);
    char e[96]; std::snprintf(e, sizeof e, "stopped_t=%.2f last_safety=%s", m.stopped_t, m.last_safety.c_str());
    report(f.n, ok, m, e);
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
