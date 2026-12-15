// DriveCore 폐루프 통합 시험 (합성). 각 시나리오의 판정 기준은 출력에 명시.
#include <cstring>
#include "sim_world.hpp"
using namespace sim;

static DriveConfig base() { DriveConfig c; c.mission.start_state = "WAIT_START"; c.mission.v_cruise = .5; return c; }
static int fails = 0;
static void report(const char* name, bool ok, const Metrics& m, const char* extra = "") {
  std::printf("%-26s %s | reached=%d collided=%d offroad=%d min_clear=%.3f lat_err p95=%.3f max=%.3f brakes=%d plan_ms p50=%.2f p95=%.2f max=%.2f t=%.1f mode=%s %s | appr=%d (%.1f/m) g2=%d kept=%d max_dk=%.2f tv_k=%.2f/m rej=%d rej_stop=%d\n",
              name, ok ? "PASS" : "FAIL", m.reached, m.collided, m.offroad, m.min_clear, pct(m.lat_err, .95), pct(m.lat_err, 1.), m.brakes,
              pct(m.plan_ms, .5), pct(m.plan_ms, .95), pct(m.plan_ms, 1.), m.t_end, m.last_mode.c_str(), extra,
              m.approvals, m.approvals / std::max(m.dist, 1e-3), m.bridges, m.kept, m.max_dk, m.tv_k / std::max(m.dist, 1e-3), m.rejected, m.rejected_stop);
  fails += !ok;
}

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  auto want = [&](const char* n) { return !only || !std::strcmp(only, n); };
  Options vo; vo.verbose = only != nullptr;
  for (int half : {4,6,15}) {
    const char* name = half==4 ? "small_ray_gap" : half==6 ? "limited_visibility" : "blind_sector";
    if (!want(name)) continue;
    Road r;
    r.build({{15,0}});
    Options o=vo;
    o.s_end=8;
    o.t_max=18;
    o.missing_half_deg=half;
    bool slowed=false, blocked=false, restarted=false;
    auto m=run(r,base(),o,[&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2&) {
      if (p.cap_source=="visibility" && p.v_cap>0 && p.v_cap<.48) slowed=true;
      if (p.cap_source=="visibility_stop") blocked=true;
      if (blocked && c.v_target>0) restarted=true;
    });
    bool ok = half==15 ? blocked && !restarted && !m.reached && m.stopped_t>2 :
              m.reached && !blocked && !m.brakes && slowed==(half==6);
    report(name,ok && !m.offroad && !m.collided,m);
  }
  // --- A. 직선 차로 추종
  if (want("lane_straight")) { Road r; r.build({{15, 0}}); Options o = vo; o.s_end = 12; auto m = run(r, base(), o);
    char e[64]; std::snprintf(e, sizeof e, "path_pub=%d path_bad=%d", m.path_pub, m.path_bad);
    report("lane_straight", m.reached && !m.offroad && pct(m.lat_err, 1.) < .05 && m.brakes == 0 && m.path_pub > 100 && m.path_bad == 0, m, e); }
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
  if (want("avoid_lane_lost")) {   // 회피 중 차선 관측 3 s 소실 -> 도로 모델 유효시간·거리 초과 후 경로 없음(정지), 충돌 없음
    Road r; r.build({{16, 0}}); Options o = vo; o.boxes = {{4.0, 0, .15, .15}}; o.s_end = 13; o.t_max = 30; o.lane_drop_t0 = 0; o.lane_drop_t1 = -1;
    bool in_avoid = false; double t_lost = -1; std::string cap_after;
    auto m = run(r, base(), o, [&](double t, const PlanTelemetry& p, const ControlTelemetry&, const Pose2&) {
      if (p.path_mode == "OBSTACLE" && !in_avoid) { in_avoid = true; t_lost = t; }
      if (in_avoid && t > t_lost + 2.0) cap_after = p.cap_source; });
    (void)m;
    Options o2 = o; o2.lane_drop_t0 = t_lost + .05; o2.lane_drop_t1 = 1e9;
    double s_lost = kNaN, s_last = 0;
    auto m2 = run(r, base(), o2, [&](double t, const PlanTelemetry& p, const ControlTelemetry&, const Pose2& q) {
      double st = r.proj({q.x, q.y}).station; if (t >= o2.lane_drop_t0 && !std::isfinite(s_lost)) s_lost = st; s_last = st;
      if (t > o2.lane_drop_t0 + 2.0) cap_after = p.cap_source; });
    double moved = s_last - s_lost; DriveConfig dc = base();
    char e[160]; std::snprintf(e, sizeof e, "lane_lost_at=%.2f moved_after=%.2f m (기준 <= road_max_m %.1f + 0.3) cap_after=%s", o2.lane_drop_t0, moved, dc.road_max_m, cap_after.c_str());
    report("avoid_lane_lost", in_avoid && !m2.collided && !m2.offroad && !m2.reached && m2.stopped_t > 0 && moved <= dc.road_max_m + .3 && cap_after == "road_stale", m2, e);
  }
  // --- C2. 라바콘 통로 (두 줄, 차로 중심에서 횡이동된 통로 / 곡선 통로)
  struct CS { const char* n; double shift, bend; };
  for (auto& cs : std::vector<CS>{{"cones_straight_shift", -.15, 0.}, {"cones_curved", 0., .06}}) {
    if (!want(cs.n)) continue;
    Road r; r.build({{18, 0}}); Options o = vo; o.s_end = 14; o.t_max = 50;
    for (int i = 0; i < 9; ++i) { double x = 4.0 + .45 * i, c = cs.shift + cs.bend * std::min(i, 8 - i);
      o.boxes.push_back({x, c + .30, .08, .08, true}); o.boxes.push_back({x, c - .30, .08, .08, true}); }
    bool entered = false, exited = false; int max_passed = 0; double wmin = kInf, wmax = 0;
    auto m = run(r, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry&, const Pose2&) {
      if (p.path_mode == "CONES") entered = true;
      if (entered && p.path_mode == "LANE") exited = true;
      max_passed = std::max(max_passed, p.cone_passed); if (std::isfinite(p.cone_width)) { wmin = std::min(wmin, p.cone_width); wmax = std::max(wmax, p.cone_width); } });
    char e[128]; std::snprintf(e, sizeof e, "entered=%d exited=%d passed=%d width=%.2f~%.2f", entered, exited, max_passed, wmin, wmax);
    report(cs.n, m.reached && !m.collided && !m.offroad && entered && exited, m, e);
  }
  if (want("cones_camera_miss")) {   // 카메라가 콘을 못 봄 -> 라바콘 진입 없음, 안전 정지 (충돌 없음)
    Road r; r.build({{18, 0}}); Options o = vo; o.s_end = 14; o.t_max = 30; o.cone_cam = false;
    for (int i = 0; i < 9; ++i) { o.boxes.push_back({4.0 + .45 * i, .15, .08, .08, true}); o.boxes.push_back({4.0 + .45 * i, -.45, .08, .08, true}); }   // 차로 중심 쪽 콘이 차로 점유
    bool entered = false; auto m = run(r, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry&, const Pose2&) { if (p.path_mode == "CONES") entered = true; });
    report("cones_camera_miss", !m.collided && !entered && (m.reached || m.stopped_t > 0), m, entered ? "entered=1" : "entered=0 (기준: 미진입, 무충돌)");
  }
  // --- C3. 갈림길 진입·종료 후 장애물 미션 연쇄 동작 (상태머신 흐름; 실제 갈림 형상은 모사하지 않음)
  // branch_then_obstacle: R2-D 에서 test_branch 로 이동 (3차로 점선쌍 도로의 V 플래그는 이제 V 오인으로 거부됨 -> 실제 분기 형상으로 시험)
  // --- D. 횡단보도 정지 (DriveCore 경유)
  if (want("crosswalk")) {
    Road r; r.build({{20, 0}}); Options o = vo; o.crosswalk_s = 9.0; o.s_end = 16; o.t_max = 45;
    o.coast_brake = o.coast_neutral = .12 * .12 / (2 * .03);   // coast_m 일치 가정
    double gap = kNaN; int stops = 0; bool was_moving = false; Footprint fp;
    DriveConfig dc = base(); dc.mission.crosswalk_margin = .05; // preserve historical 5 cm acceptance bounds
    auto m = run(r, dc, o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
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
    {"fault_scan_no_returns", [](Options& o) { o.scan_blind_t = 4.0; }, true},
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
