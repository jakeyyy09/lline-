// (R3.1h) 공통 계획 모드 판단 시험: 기본 경로 차체 영역 검사 + 카메라 확인(A안) / 목표 차로 / 인계(복귀) / 섬 목표 필수. 합성 입력, 모터 미사용.
//  - R3.1/R3.1b 원호 전용 판정(path_blocked·on_arc)은 기본 경로(현재 확정 경로) 실제 추종 rollout 차체 영역 검사로 통합:
//    원호 위 장애물을 차선 모델 중심선 기준이 놓치는 실차 조건(run80_20261211_202026)을 같은 검사로 검출
//  - R3.1g 회피 종료(대상 기억·정렬)는 인계 후보 공통 검증 + TrajectoryPlanner 실제 선택으로 대체
#include <cmath>
#include <cstdio>
#include <cstring>
#include "tt02_core/missions.hpp"
#include "tt02_core/trajectory_planner.hpp"
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const std::string& detail = "") { std::printf("%-56s %s %s\n", name, ok ? "PASS" : "FAIL", detail.c_str()); fails += !ok; }
static Polyline box_pts(double cx, double cy, double h = .075) {
  Polyline p; for (double t = -h; t <= h + 1e-9; t += .01) { p.push_back({cx - h, cy + t}); p.push_back({cx + h, cy + t}); p.push_back({cx + t, cy - h}); p.push_back({cx + t, cy + h}); } return p;
}
static Polyline right_arc(double R, double ang) {   // 원점·+x 방향 출발 우회전 원호 (후방 .2 m 직선 포함)
  Polyline p; for (double x = -.2; x < -.01; x += .025) p.push_back({x, 0});
  for (double a = 0; a <= ang + 1e-9; a += .02) p.push_back({R * std::sin(a), -R * (1 - std::cos(a))}); return p;
}
static Vec2 arc_at(double R, double s) { double a = s / R; return {R * std::sin(a), -R * (1 - std::cos(a))}; }
static Polyline line_y(double y, double x0 = -.2, double x1 = 3.0) { Polyline p; for (double x = x0; x <= x1 + 1e-9; x += .025) p.push_back({x, y}); return p; }
static RoadFrame straight_road(double y0 = 0, double yaw = 0, std::vector<double> lanes = {0., .52, -.52}, double dl = .78, double dr = -.78) {
  RoadFrame r; for (double u = -.6; u <= 3.5; u += .05) r.center.push_back({u * std::cos(yaw), y0 + u * std::sin(yaw)});
  r.lanes = lanes; r.d_left = dl; r.d_right = dr; return r;
}
static LocalScene mk_road(RoadFrame f) {
  LocalScene r; r.ok = true; r.frame = f; Projection pv = project(r.frame.center, {0, 0}); double bd = 1e9;
  for (double l : r.frame.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); r.lane_d = l; }
  return r;
}
// MissionManager::base_path 와 같은 기본 경로 rollout
static void base(MissionBoard& b, const Polyline& path, double k = 0, double v = .25, double ahead = 1.6) {
  b.base_poses.clear(); b.base_len = 0; Reference ref; if (!ref.build(path)) return;
  rollout(ref, nullptr, Pose2{}, k, std::max(v, .2), std::min(ahead, ref.end() - .05), SteerModel{}, b.base_poses);
  for (size_t i = 1; i < b.base_poses.size(); ++i) b.base_len += std::hypot(b.base_poses[i].x - b.base_poses[i - 1].x, b.base_poses[i].y - b.base_poses[i - 1].y);
}
static bool hit(const MissionBoard& b, const Polyline& pts, const DriveConfig& cfg) {
  return SafetySupervisor::free_distance(b.base_poses, pts, cfg.fp, cfg.avoid.margin, nullptr) < b.base_len - 1e-6;
}

int main() {
  DriveConfig cfg; const double R = 1.25;
  // ---------- 1. 기본 경로 차체 영역 검사 (원호 포함, 차로 중심 기준 판정 대체) ----------
  {
    MissionBoard b(cfg.mission); base(b, right_arc(R, 1.9), -1 / R);   // 원호 추종 중 (적용 곡률 = 원호 곡률)
    Vec2 q = arc_at(R, 1.30); Polyline on = box_pts(q.x, q.y, .05);
    RoadFrame lane = straight_road(.0, .35);
    const bool lb = LatticeSearch::lane_blocked(lane, on, 0., 1.6, .20);
    char d1[160]; double fr = SafetySupervisor::free_distance(b.base_poses, on, cfg.fp, cfg.avoid.margin, nullptr);
    std::snprintf(d1, sizeof d1, "lane=%d free=%.2f/%.2f end=(%.2f,%.2f)", lb, fr, b.base_len, b.base_poses.empty() ? 0 : b.base_poses.back().x, b.base_poses.empty() ? 0 : b.base_poses.back().y);
    check("B1_obstacle_on_arc_missed_by_lane_center_detected_by_base_path", !lb && hit(b, on, cfg), d1);
    Vec2 n{q.x + .30 * std::sin(1.30 / R), q.y + .30 * std::cos(1.30 / R)};
    check("B2_point_beside_arc_outside_footprint_ignored", !hit(b, box_pts(n.x, n.y, .02), cfg));
    Vec2 far = arc_at(R, 1.6 + cfg.fp.front + cfg.avoid.margin + .10);   // 검사 범위 = 후륜축 1.6 m + 차체 앞 .31 + 여유
    check("B3_point_beyond_blocked_ahead_plus_body_ignored", !hit(b, box_pts(far.x, far.y, .02), cfg));
  }
  // ---------- 2. 진입: A안(카메라 확인 대상이 기본 경로를 막음) / 미확인 감속 / 계획 불가 감속 ----------
  auto entry = [&](const char* name, bool confirm, double road_y0, bool exp_trigger, const char* exp_cap, int side = 0, RoadFrame* rfp = nullptr, bool with_box = true) {
    TrajectoryPlanner planner(cfg); ObstacleMission ob(cfg,planner); MissionBoard b(cfg.mission); PlanTelemetry tel; b.tel = &tel;
    LocalScene road = mk_road(rfp ? *rfp : straight_road(road_y0));
    Polyline lane_path = line_y(0.);   // 기본 경로 = 현재 차선 경로 (차량 위치 직진)
    Polyline pts = with_box ? box_pts(1.4, 0., .075) : Polyline{};
    base(b, lane_path); b.target_side = side;
    PlanContext c; c.t = 2.0; c.odo = 5; c.speed = .25; c.pts = &pts; c.road = &road;
    if (confirm) { b.obstacle_blocking = true; b.obstacle_pts = pts; }
    ob.observe(c, b);
    bool tr = ob.trigger(c, b);
    MissionPlan p; p.v_cap = cfg.mission.v_cruise; p.cap_source = "cruise"; if (!tr) ob.advise_idle(c, b, p);
    char buf[200]; std::snprintf(buf, sizeof buf, "trigger=%d(%s) cap=%s v=%.2f %s", tr, tr ? ob.entry_reason() : "-", p.cap_source.c_str(), p.v_cap, tel.avoid_reason.c_str());
    check(name, tr == exp_trigger && (!exp_cap || p.cap_source == exp_cap), buf);
    return tr ? std::string(ob.entry_reason()) : std::string();
  };
  entry("M1_confirmed_obstacle_blocks_base_path_enters", true, 0., true, nullptr);
  entry("M2_confirmed_but_no_plan_slows_keeps_base_path", true, 1.0, false, "blocked_no_plan");   // 차량이 도로 모델 밖 (코너 도중 불일치 근사)
  entry("M4_unconfirmed_block_slows_no_entry", false, 0., false, "lane_blocked_unconfirmed");
  entry("M5_no_block_no_action", false, 0., false, "cruise", 0, nullptr, false);
  // ---------- 3. 목표 차로 (카메라 무관, 긍정 근거) ----------
  {
    RoadFrame right3 = straight_road(0., 0., {0., .52, 1.04}, 1.30, -.26);   // 자차 = 오른쪽 차로, 왼쪽에 두 차로 관측
    std::string r = entry("G1_goal_left_two_lanes_exist_enters_without_camera", false, 0., true, nullptr, +1, &right3, false);
    check("G1b_entry_reason_lane_change", r == "lane_change", r);
    RoadFrame left = straight_road(0., 0., {0., -.52, -1.04}, .26, -1.30); left.edge_left = 1;   // 자차 = 가장 왼쪽 차로
    entry("G2_goal_left_already_leftmost_no_entry", false, 0., false, "cruise", +1, &left, false);
    RoadFrame own = straight_road(0., 0., {0.}, .26, -.26);   // 자차 차로만 관측 (경계 미상): 근거 없음 -> 진입 없음
    entry("G3_goal_unknown_boundary_no_entry", false, 0., false, "cruise", +1, &own, false);
  }
  // ---------- 4. 인계(복귀): 차선 후보 + 새 스캔 + 횡오차 + 목표 적합 -> TrajectoryPlanner 실제 선택 -> 전환 ----------
  auto handover = [&](const char* name, Polyline pts, double cand_y, int side, int edge_left, bool scan, bool island, bool exp_done) {
    TrajectoryPlanner planner(cfg); ObstacleMission ob(cfg,planner); MissionBoard b(cfg.mission); PlanTelemetry tel; b.tel = &tel; b.active = "OBSTACLE";
    RoadFrame rf = straight_road(0., 0., {0., -.52, -1.04}, .26, -1.30); rf.edge_left = edge_left;   // 자차 = 가장 왼쪽 차로
    LocalScene road = mk_road(rf); ScanFrame sf; road.scan_fresh=scan;
    PlanContext c; c.t = 3.0; c.odo = 6; c.speed = .3; c.pts = &pts; c.road = &road; c.scan = scan ? &sf : nullptr; c.new_lane = nullptr;
    ActivePath cur; cur.world = line_y(0.); cur.source = PathSource::Avoid; cur.stamp = 2.9; cur.odo = 5.97; c.active = &cur;
    b.target_side = side; b.lane_cand = line_y(cand_y);
    if (island) b.island_w = line_y(-.30, 1.0, 2.5);   // 섬 경계 기억 (오른쪽, 경로와 무관한 위치)
    ob.observe(c, b);
    MissionPlan plan; plan.v_cap = .3; plan.path = PathRequest::Avoid;
    TrajectoryResult ar=planner.plan(c,plan,tel,&ob);
    ob.finalize(c, ar.next, plan);
    MissionPlan p2; auto res = ob.update(c, b, p2);
    const bool done = res.next == MissionNext::Lane;
    check(name, done == exp_done, std::string("cand=") + to_string(ar.next.source) + " arb=" + ar.how + " rej=" + ar.reject + " " + p2.info + " why=" + res.why);
  };
  handover("H1_passed_obstacle_lane_safe_hands_over", box_pts(-.6, 0., .075), 0., 0, -1, true, false, true);
  handover("H2_obstacle_still_on_lane_path_no_handover", box_pts(.8, 0., .075), 0., 0, -1, true, false, false);
  handover("H3_target_decided_no_yellow_evidence_no_handover", Polyline{}, 0., +1, 0, true, false, false);
  handover("H4_target_decided_yellow_evidence_hands_over", Polyline{}, 0., +1, 1, true, false, true);
  handover("H5_lane_candidate_on_old_lane_no_forced_return", Polyline{}, -.52, 0, -1, true, false, false);
  handover("H6_no_fresh_scan_no_handover", Polyline{}, 0., 0, -1, false, false, false);
  handover("H7_island_memory_with_target_defers_to_branch", Polyline{}, 0., +1, 1, true, true, false);
  // ---------- 5. 섬 확인 시 목표 영역 필수: 목표 쪽 도달 불가면 경로 없음 (반대 방향 진입 금지) ----------
  {
    LatticeSearch P; P.cfg = cfg.avoid; P.fp = cfg.fp;
    RoadFrame rf = straight_road(0.); rf.goal = .52;
    Polyline isl; for (double x = .7; x <= 3.0; x += .05) { isl.push_back({x, .0}); isl.push_back({x, .26}); isl.push_back({x, -.26}); }   // 꼭짓점 .7 m, 섬 = 중앙 차로
    Polyline left_block = box_pts(1.2, .52, .12);   // 목표(왼쪽) 차로 막힘
    for (auto& q : left_block) isl.push_back(q);
    rf.goal_hard = true; AvoidPlan hard = P.plan(rf, isl, 0, .3, {});
    rf.goal_hard = false; AvoidPlan soft = P.plan(rf, isl, 0, .3, {});
    check("I1_island_goal_unreachable_hard_no_path", !hard.ok && hard.goal_state == 3, hard.reason + " gs=" + std::to_string(hard.goal_state));
    check("I2_same_case_soft_goal_reports_unreachable_state", soft.goal_state == 3 || !soft.ok, soft.reason + " gs=" + std::to_string(soft.goal_state));
    RoadFrame rf2 = straight_road(0.); rf2.goal = .52; rf2.goal_hard = true;
    Polyline isl2; for (double x = 2.0; x <= 3.4; x += .05) { isl2.push_back({x, .0}); isl2.push_back({x, .26}); isl2.push_back({x, -.26}); }
    AvoidPlan ok2 = P.plan(rf2, isl2, 0, .3, {});
    check("I3_island_far_enough_goal_reached", ok2.ok && ok2.goal_state == 1, ok2.reason + " gs=" + std::to_string(ok2.goal_state));
    // 목표 비용이 높은 것(2)과 도달 불가(3) 구분: 목표 차로에 장애물 -> 목표 영역 종단 경로는 있으나(장애물 뒤) 현재 차로 유지보다 비용 높음은 w_goal 로 거의 발생 안 함,
    //   계획 거리 밖 목표(3차로 이동)는 3
    RoadFrame rf3 = straight_road(0., 0., {0., .52, 1.04, 1.56}, 1.82, -.26); rf3.goal = 1.56;
    AvoidPlan far3 = P.plan(rf3, Polyline{}, 0, .3, {});
    check("I4_three_lanes_within_horizon_reports_unreachable_not_fixed_rule", far3.ok && far3.goal_state == 3, far3.reason + " gs=" + std::to_string(far3.goal_state));
    RoadFrame rf4 = straight_road(0., 0., {0., .52, 1.04}, 1.30, -.26); rf4.goal = 1.04;
    AvoidPlan two = P.plan(rf4, Polyline{}, 0, .3, {});
    check("I5_two_lanes_decided_by_actual_path_existence", two.ok && (two.goal_state == 1 || two.goal_state == 3), two.reason + " gs=" + std::to_string(two.goal_state));
  }
  std::printf("fails=%d\n", fails);
  return fails ? 1 : 0;
}
