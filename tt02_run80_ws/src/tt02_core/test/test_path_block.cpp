// R3.1 결함 시험: 실제 추종 경로 기준 장애물 막힘 판정 (실차 기록 run80_20261211_202026 재현 조건의 단순화). 합성 입력, 모터 미사용.
//  - 실차: 우코너 원호 추종 중 원호 위 장애물(약 1.6 m)을 차선 모델 중심선 기준 판정(lane_blocked)이 놓침
//    (코너 출구 확폭부에서 중심선이 실제 진행 방향과 다름) -> 0.85 m 에서 늦게 진입, 17.8° 미정렬로 회피 경로 없음
//  - 수정: 코너 원호 추종 중 추종 경로 기준 점유(path_blocked) 추가 (DriveCore: 원호 추종 중에만 판정).
//    path_blocked 만이면 회피 경로가 계획될 때만 장애물 미션 진입, 아니면 감속(v_block) + 기존 추종 유지 (근접 정지는 SafetySupervisor)
#include <cmath>
#include <cstdio>
#include <cstring>
#include "tt02_core/missions.hpp"
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const char* detail = "") { std::printf("%-52s %s %s\n", name, ok ? "PASS" : "FAIL", detail); fails += !ok; }
static Polyline box_pts(double cx, double cy, double h = .075) {
  Polyline p; for (double t = -h; t <= h + 1e-9; t += .01) { p.push_back({cx - h, cy + t}); p.push_back({cx + h, cy + t}); p.push_back({cx + t, cy - h}); p.push_back({cx + t, cy + h}); } return p;
}
static Polyline right_arc(double R, double ang) {   // 원점·+x 방향 출발 우회전 원호 (후방 .2 m 직선 포함)
  Polyline p; for (double x = -.2; x < 0; x += .025) p.push_back({x, 0});
  for (double a = 0; a <= ang + 1e-9; a += .02) p.push_back({R * std::sin(a), -R * (1 - std::cos(a))}); return p;
}
static Vec2 arc_at(double R, double s) { double a = s / R; return {R * std::sin(a), -R * (1 - std::cos(a))}; }
static RoadFrame straight_road(double y0 = 0, double yaw = 0) {   // 차량좌표 직선 도로 (중심선이 (0,y0) 를 지나고 방향 yaw), 3차로
  RoadFrame r; for (double u = -.6; u <= 3.5; u += .05) r.center.push_back({u * std::cos(yaw), y0 + u * std::sin(yaw)});
  r.lanes = {0., .52, -.52}; r.d_left = .78; r.d_right = -.78; return r;
}

int main() {
  const double R = 1.25, bh = .15, bw = .20;   // 실차 원호 반경(k .8) / 막힘 판정 기본값 blocked_ahead 1.6, blocked_half .20
  // ---------- 1. 판정 함수 ----------
  {
    Polyline arc = right_arc(R, 1.4);   // 원호 길이 1.75 m
    Vec2 q = arc_at(R, 1.35); Polyline pts = box_pts(q.x, q.y, .05);
    RoadFrame lane = straight_road(.0, .35);   // 차선 모델 중심선: 차량 기준 약 20° 좌향 (실차 확폭부 중심선 오차 근사)
    double s_lane, s_path;
    bool lb = CorridorPlanner::lane_blocked(lane, pts, 0., 1.6, bw, &s_lane), pb = CorridorPlanner::path_blocked(arc, pts, 1.6, bw, &s_path);
    char buf[160]; std::snprintf(buf, sizeof buf, "lane=%d path=%d s_path=%.2f (기준: 차선 기준은 놓치고 원호 기준은 1.30 m 부근 검출)", lb, pb, s_path);
    check("P1_obstacle_on_arc_missed_by_lane_center_detected", !lb && pb && s_path > 1.2 && s_path < 1.4, buf);
    Vec2 n{q.x + .30 * std::sin(1.35 / R), q.y + .30 * std::cos(1.35 / R)};   // 원호 법선 방향 .30 m (차체 반폭 .09 + .20 밖)
    Polyline side = box_pts(n.x, n.y, .02);
    check("P2_point_beside_arc_beyond_half_width_ignored", !CorridorPlanner::path_blocked(arc, side, 1.6, bw));
    Vec2 far = arc_at(R, 1.70); Polyline fp = box_pts(far.x, far.y, .02);
    check("P3_point_beyond_blocked_ahead_ignored", !CorridorPlanner::path_blocked(arc, fp, 1.6, bw));
    Polyline shortp = right_arc(R, .6);   // 원호 .75 m: 끝 밖 연장선 위 점은 경로 점유 아님
    Vec2 e = arc_at(R, .75); Polyline ext = box_pts(e.x + .5 * std::cos(.6), e.y - .5 * std::sin(.6), .02);
    check("P4_point_on_extension_beyond_path_end_ignored", !CorridorPlanner::path_blocked(shortp, ext, 1.6, bw));
  }
  // ---------- 2. 장애물 미션 진입 ----------
  DriveConfig cfg;
  auto run = [&](const char* name, bool lane_blk, bool path_blk, bool confirm, double road_yaw, double road_y0, bool exp_trigger, const char* exp_cap, bool on_arc = true, bool road_ok = true) {
    // (R3.1g) 상자는 자차 차로(도로 모델에서 차량에 가장 가까운 차로) 중앙 전방 1.4 m: 매칭 점(obstacle_pts)도 실제 sense_obstacles 와 같이 전달
    ObstacleMission ob(cfg); MissionBoard b(cfg.mission); PlanTelemetry tel; b.tel = &tel;
    LocalRoad road; road.ok = road_ok; road.on_arc = on_arc; road.frame = straight_road(road_y0, road_yaw);
    { Projection pv = project(road.frame.center, {0, 0}); double bd = 1e9; for (double l : road.frame.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); road.lane_d = l; } }
    Polyline pts = box_pts(1.4, road_y0 + road.lane_d, .075);
    road.blocked = lane_blk; road.path_blocked = path_blk; road.path_block_s = 1.3;
    PlanContext c; c.t = 2.0; c.odo = 5; c.speed = .25; c.pts = &pts; c.road = &road;
    if (confirm) { b.obstacle_blocking = true; b.obstacle_pts = pts; ob.observe(c, b); }
    bool tr = ob.trigger(c, b);
    MissionPlan p; p.v_cap = cfg.mission.v_cruise; p.cap_source = "cruise"; ob.advise_idle(c, b, p);
    char buf[200]; std::snprintf(buf, sizeof buf, "trigger=%d cap=%s v=%.2f probe=%s", tr, p.cap_source.c_str(), p.v_cap, tel.avoid_reason.c_str());
    check(name, tr == exp_trigger && (!exp_cap || (p.cap_source == exp_cap && (!std::strcmp(exp_cap, "cruise") || p.v_cap <= cfg.mission.v_block + 1e-9))), buf);
  };
  // 정렬된 도로 + 추종 경로만 막힘 + 카메라 확인: 회피 경로 계획 가능 -> 진입
  run("M1_path_only_blocked_plan_ok_enters", false, true, true, 0., 0., true, nullptr);
  // 차량이 도로 모델 밖(실차 코너 도중 vehicle_outside_corridor 근사): 진입 대신 감속 + 기존 추종 유지
  run("M2_path_only_blocked_no_plan_slows_not_enter", false, true, true, 0., 1.0, false, "path_blocked_no_plan");
  // 차로 기준 막힘은 기존과 동일: 계획 가능 여부와 무관하게 즉시 진입 (정지·재계획은 미션이 처리)
  run("M3_lane_blocked_not_on_arc_enters_as_before", true, false, true, 0., 1.0, true, nullptr, false);
  // (R3.1b) 원호 추종 중 차로 기준 막힘: 원호 기준 막힘과 같은 규칙 (실차 run80_20261211_212459)
  run("M6_arc_lane_blocked_plan_ok_enters", true, false, true, 0., 0., true, nullptr);
  run("M7_arc_lane_blocked_no_plan_slows_not_enter", true, false, true, 0., 1.0, false, "arc_blocked_no_plan");
  run("M8_arc_lane_and_path_blocked_no_plan_slows", true, true, true, 0., 1.0, false, "arc_blocked_no_plan");
  run("M9_arc_lane_blocked_road_stale_slows_not_enter", true, false, true, 0., 0., false, "arc_blocked_no_plan", true, false);
  // 카메라 미확인: 진입 없음, 확인 전 감속
  run("M4_path_blocked_unconfirmed_slows", false, true, false, 0., 0., false, "lane_blocked_unconfirmed");
  // 막힘 없음: 진입·감속 없음
  run("M5_no_block_no_action", false, false, true, 0., 0., false, "cruise");
  // (R3.1b) 막힘 판정 깜빡임: 원호 추종 중 확인된 막힘 뒤 판정이 꺼져도 obstacle_mem_s 동안 감속 유지, 원호 종료 시 해제
  {
    ObstacleMission ob(cfg); MissionBoard b(cfg.mission); PlanTelemetry tel; b.tel = &tel;
    Polyline pts = box_pts(1.4, .48, .075);   // (R3.1g) 자차 차로(lane_d -.52) 중앙 전방 상자, 매칭 점 전달
    LocalRoad road; road.ok = true; road.on_arc = true; road.frame = straight_road(1.0, 0.); road.lane_d = -.52; road.blocked = true; road.block_s = 1.3;
    PlanContext c; c.odo = 5; c.speed = .25; c.pts = &pts; c.road = &road;
    auto tick = [&](double t) { c.t = t; ob.observe(c, b); bool tr = ob.trigger(c, b); MissionPlan p; p.v_cap = cfg.mission.v_cruise; p.cap_source = "cruise"; ob.advise_idle(c, b, p); return std::make_pair(tr, p); };
    b.obstacle_blocking = true; b.obstacle_pts = pts; auto r1 = tick(2.0); b.obstacle_blocking = false; b.obstacle_pts.clear();
    road.blocked = false; auto r2 = tick(2.05);
    auto r3 = tick(2.0 + cfg.mission.obstacle_mem_s + .1);
    road.on_arc = false; auto r4 = tick(2.10);
    char buf[200]; std::snprintf(buf, sizeof buf, "blk:%s/%.2f off:%s/%.2f(%s) late:%s arc_end:%s", r1.second.cap_source.c_str(), r1.second.v_cap,
                                 r2.second.cap_source.c_str(), r2.second.v_cap, tel.avoid_reason.c_str(), r3.second.cap_source.c_str(), r4.second.cap_source.c_str());
    check("M10_arc_block_flicker_holds_slow_then_releases", !r1.first && !r2.first && r1.second.cap_source == "arc_blocked_no_plan" && r2.second.cap_source == "arc_blocked_no_plan"
          && r2.second.v_cap <= cfg.mission.v_block + 1e-9 && r3.second.cap_source == "cruise" && r4.second.cap_source == "cruise", buf);
  }
  // ---------- 3. (R3.1g) 장애물 미션 진입·종료 = 카메라-LiDAR 매칭 대상 기준 (실차 run80_20261212_051441·003813) ----------
  {
    auto mk_road = [](double y0) { LocalRoad r; r.ok = true; r.on_arc = false; r.frame = straight_road(y0, 0.);
      Projection pv = project(r.frame.center, {0, 0}); double bd = 1e9; for (double l : r.frame.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); r.lane_d = l; } return r; };
    auto enter_box = [&](ObstacleMission& ob, MissionBoard& b, Polyline& box) {   // t=2.0, 자세 원점: 자차 차로 전방 1.4 m 상자 카메라 매칭 -> 진입
      LocalRoad road = mk_road(0.); road.blocked = true; PlanContext c; c.t = 2.0; c.odo = 5; c.speed = .3; c.pts = &box; c.road = &road;
      b.obstacle_blocking = true; b.obstacle_pts = box; ob.observe(c, b); b.obstacle_blocking = false; b.obstacle_pts.clear();
      const bool tr = ob.trigger(c, b); if (tr) { ob.enter(c, b); b.active = ob.name(); } return tr; };
    auto exit_at = [&](ObstacleMission& ob, MissionBoard& b, PlanContext& c) {   // 새 카메라 프레임 없음 (obstacle_blocking false, 매칭 점 없음)
      PlanTelemetry tel; b.tel = &tel; ob.observe(c, b); MissionPlan p; ob.propose(c, p, tel); MissionPlan p2; return ob.update(c, b, p2).why == "avoid_done"; };
    // E1: 상자가 자차 차로 전방에 그대로 있고 카메라 프레임이 3 s 끊김(확인 기억 만료) -> 종료하지 않음 (프레임 미수신 != 해제)
    {
      ObstacleMission ob(cfg); MissionBoard b(cfg.mission); Polyline box = box_pts(1.4, 0., .075);
      const bool tr = enter_box(ob, b, box);
      LocalRoad road = mk_road(0.); road.blocked = true; PlanContext c; c.t = 5.0; c.odo = 5; c.speed = .3; c.pts = &box; c.road = &road;
      const bool done = exit_at(ob, b, c);
      check("E1_target_ahead_camera_silent_no_exit", tr && !done, tr ? (done ? "avoid_done (조기 종료)" : "유지") : "진입 실패");
    }
    // E2: 상자 통과(차량 뒤 .6 m) 후 정렬 + 자차 차로 전방 1.0 m 비매칭 기둥(LiDAR 만, road.blocked) -> 종료 (기둥은 일반 주행의 경로 검사·안전 감시가 판단)
    {
      ObstacleMission ob(cfg); MissionBoard b(cfg.mission); Polyline box = box_pts(1.4, 0., .075);
      const bool tr = enter_box(ob, b, box);
      Polyline pole = box_pts(1.0, 0., .02); LocalRoad road = mk_road(0.); road.blocked = true;
      PlanContext c; c.t = 5.0; c.odo = 7; c.speed = .3; c.pose = {2.0, 0., 0.}; c.pts = &pole; c.road = &road;
      const bool done = exit_at(ob, b, c);
      check("E2_target_passed_unmatched_pole_ahead_exits", tr && done, tr ? (done ? "avoid_done" : "유지 (기둥이 종료 차단)") : "진입 실패");
    }
    // E3: 매칭 상자 확인 직후(기억 시간 안) 차로 변경, 새 차로 전방에 비매칭 기둥 -> 기둥으로는 진입하지 않음, 확인 전 감속만 (실차 run80_20261212_003813 유형)
    {
      ObstacleMission ob(cfg); MissionBoard b(cfg.mission); Polyline box = box_pts(1.4, 0., .075);
      LocalRoad r0 = mk_road(0.); r0.blocked = true; PlanContext c0; c0.t = 2.0; c0.odo = 5; c0.pts = &box; c0.road = &r0;
      b.obstacle_blocking = true; b.obstacle_pts = box; ob.observe(c0, b); b.obstacle_blocking = false; b.obstacle_pts.clear();
      Polyline pole = box_pts(1.0, 0., .02); LocalRoad road = mk_road(.52); road.blocked = true;   // 자차 = 오른쪽 차로 중앙, 상자 = 왼쪽(원래) 차로
      PlanContext c; c.t = 2.3; c.odo = 5.3; c.speed = .3; c.pose = {.3, -.52, 0.}; c.pts = &pole; c.road = &road;
      ob.observe(c, b); const bool tr = ob.trigger(c, b); MissionPlan p; p.v_cap = cfg.mission.v_cruise; p.cap_source = "cruise"; ob.advise_idle(c, b, p);
      char buf[120]; std::snprintf(buf, sizeof buf, "trigger=%d cap=%s v=%.2f", tr, p.cap_source.c_str(), p.v_cap);
      check("E3_unmatched_block_within_confirm_memory_no_entry", !tr && p.v_cap <= cfg.mission.v_block + 1e-9, buf);
    }
  }
  std::printf("fails=%d\n", fails);
  return fails ? 1 : 0;
}
