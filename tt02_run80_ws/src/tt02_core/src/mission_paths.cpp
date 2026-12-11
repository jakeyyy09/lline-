// 경로 미션: LaneFollow / Obstacle / Cones / Branch / Parking. (R2-A 동작 그대로 이관)
#include <cstdio>
#include <cstring>
#include "tt02_core/fork.hpp"
#include "tt02_core/g2_join.hpp"
#include "tt02_core/missions.hpp"

namespace tt02 {
namespace {
bool is_active(const MissionBoard& b, const char* n) { return !std::strcmp(b.active, n); }
}  // namespace

// ================= LaneFollow =================
LaneFollowMission::LaneFollowMission(const DriveConfig& c) : c_(c) { corner_.width = c.lane_width; }
void LaneFollowMission::reset() { good_t_ = -1e18; good_odo_ = 0; }   // 코너 추적기(인식)는 유지
void LaneFollowMission::perceive(const PlanContext& c, MissionBoard& b) {
  cand_.reset(); arc_cand_.reset();
  if (!c.new_lane) return;
  // (R3.1d) 갈림길 경로(BRANCH) 추종 중에는 코너 추적 누적 안 함 (섬 경계선 꺾임을 코너 안쪽선으로 고정하지 않도록). 그 밖의 코너 동작은 그대로
  if (c.last_path == PathRequest::Branch) { corner_.reset(); corner_dir_ = 0; return; }
  const LaneFrame& f = *c.new_lane; const Pose2& P = c.pose;
  CornerOutput co = corner_.update(f.has_left ? &f.left : nullptr, f.has_right ? &f.right : nullptr, f.center, f.pose, f.odo, f.stamp,
                                   f.left_yellow != 0, f.right_yellow != 0);
  if (b.tel) { b.tel->corner_status = co.status; b.tel->corner_dir = co.direction; }
  corner_dir_ = co.direction;
  if (co.use_arc && corner_.arc_allowed(P, c.odo, c.t)) {
    arc_cand_ = co.arc_world;
    cand_ = to_world(P, co.arc_world.moved(P).sample(-.05, co.arc_world.radius * co.arc_world.angle + .6, .025));
  } else if (co.reference_valid) cand_ = to_world(f.pose, co.reference);
}
MissionResult LaneFollowMission::update(const PlanContext&, MissionBoard&, MissionPlan& p) { p.path = PathRequest::Lane; return {}; }
std::optional<ActivePath> LaneFollowMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry&) {
  if (!cand_ || !usable_path(to_local(c.pose, *cand_), .50, 6)) return std::nullopt;
  good_t_ = c.t; good_odo_ = c.odo;
  return make_path(*cand_, arc_cand_ ? PathSource::Arc : PathSource::Lane, c, arc_cand_);
}
bool LaneFollowMission::keep(const PlanContext& c, const MissionPlan&, ActivePath& cur) const {
  if (cur.world.size() < 2 || !(cur.source == PathSource::Lane || cur.source == PathSource::Arc || cur.source == PathSource::Hold)) return false;
  bool arc_keep = cur.arc && corner_.arc_allowed(c.pose, c.odo, c.t);
  bool hold_ok = c.t - good_t_ <= c_.lane_hold_s && std::abs(c.odo - good_odo_) <= c_.lane_hold_m && path_ahead(cur, c.pose) >= .25;
  if (!arc_keep && !hold_ok) return false;
  // 새 프레임이 없을 때는 기존 승인 경로 그대로 (라벨 유지). 새 프레임이 거부된 경우만 Hold
  if (!arc_keep && (c.new_lane || cur.source == PathSource::Hold)) { cur.source = PathSource::Hold; cur.arc.reset(); }
  else if (!arc_keep) cur.arc.reset();
  return true;
}
bool LaneFollowMission::verify(const PlanContext& c, const MissionPlan&, const Polyline& local) const {
  if (!usable_path(local, .50, 6)) return false;
  if (!c.last_lane) return true;
  const LaneFrame& f = *c.last_lane;   // 관측 차로 경계(현재 차량좌표) 안쪽 .035 m
  Polyline l, r; if (f.has_left) l = to_local(c.pose, to_world(f.pose, f.left)); if (f.has_right) r = to_local(c.pose, to_world(f.pose, f.right));
  return inside_edges(local, f.has_left ? &l : nullptr, f.has_right ? &r : nullptr);
}
bool LaneFollowMission::blend_ok(const PlanContext&, const MissionPlan&, const ActivePath& cur) const {
  return cur.source == PathSource::Lane && corner_dir_ == 0;
}
void LaneFollowMission::finalize(const PlanContext& c, const ActivePath& next, MissionPlan& p) const {
  if (c.last_lane && c.t - c.last_lane->stamp > c_.lane_max_age && !(next.arc && corner_.arc_allowed(c.pose, c.odo, c.t))) {
    p.v_cap = std::min(p.v_cap, 0.); p.cap_source = "lane_stale";
  }
}

namespace {
// 노란 관측선 -> 다리: 최소 x 점이 선 내부이면 V 로 보고 그 점에서 두 다리로 분리 (각 다리 x 증가 순, 점 6개 이상)
std::vector<Polyline> yellow_legs(const LaneFrame& f) {
  std::vector<Polyline> out;
  for (auto& l : f.observed) {
    if (l.kind != 'Y') continue;
    Polyline p; for (auto& q : l.xy) if (std::isfinite(q.x) && std::isfinite(q.y)) p.push_back(q);
    if (p.size() < 6) continue;
    size_t k = 0; for (size_t i = 1; i < p.size(); ++i) if (p[i].x < p[k].x) k = i;
    for (Polyline g : {Polyline(p.begin(), p.begin() + k + 1), Polyline(p.begin() + k, p.end())}) {
      if (g.size() < 6) continue;
      if (g.front().x > g.back().x) std::reverse(g.begin(), g.end());
      out.push_back(std::move(g));
    }
  }
  return out;
}
double median_y(const Polyline& g) { std::vector<double> v; for (auto& q : g) v.push_back(q.y); std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; }
// 외곽 노란선 = 선택 방향(s)으로 가장 바깥 노란 다리 (s*y >= .15)
const Polyline* outer_leg(const std::vector<Polyline>& legs, int s) {
  const Polyline* o = nullptr; for (auto& g : legs) if (!o || s * median_y(g) > s * median_y(*o)) o = &g;
  return o && s * median_y(*o) >= .15 ? o : nullptr;
}
// 섬 경계선 후보: 외곽선이 아닌 노란 다리 중 s*y >= -.15 이고 외곽선보다 .2 m 이상 안쪽
bool inner_leg_ok(const Polyline& g, const Polyline* outer, int s) {
  double m = s * median_y(g); return &g != outer && m >= -.15 && !(outer && m > s * median_y(*outer) - .2);
}
bool island_leg(const LaneFrame& f, int side, double width) {   // 선택 차로 안쪽(외곽 노란선에서 .2 ~ 차로폭+.3 m)에 섬(V·역 V) 노란선이 보이는지
  const int s = side > 0 ? 1 : -1; std::vector<Polyline> legs = yellow_legs(f); const Polyline* o = outer_leg(legs, s);
  if (!o) return false;
  for (auto& g : legs) { double gap = s * (median_y(*o) - median_y(g)); if (&g != o && gap >= .2 && gap <= width + .3) return true; }
  return false;
}
}  // namespace

// ================= Obstacle =================
ObstacleMission::ObstacleMission(const DriveConfig& c) : c_(c) { gen_.planner.cfg = c.avoid; gen_.planner.fp = c.fp; }
void ObstacleMission::reset() { gen_.reset(); done_ = false; obs_odo_ = kNaN; obs_t_ = -1e18; block_t_ = -1e18; exit_odo_ = -1e18; arc_block_t_ = -1e18; }
void ObstacleMission::observe(const PlanContext& c, MissionBoard& b) {   // 카메라 obstacle 이 LiDAR 군집과 유일 매칭될 때만 기억 (LiDAR 막힘과 함께 진입 조건)
  if (b.obstacle_blocking && c.t >= block_t_) { obs_odo_ = c.odo; obs_t_ = c.t; }   // (R3.1d A안) 막힘 군집 자체의 매칭만
}
bool ObstacleMission::confirmed(const PlanContext& c) const {
  const MissionConfig& m = c_.mission;
  return c.t >= block_t_ && std::isfinite(obs_odo_) && c.odo - obs_odo_ <= m.obstacle_mem_m && c.t - obs_t_ <= m.obstacle_mem_s;
}
bool ObstacleMission::trigger(const PlanContext& c, const MissionBoard& b) const {
  if (!confirmed(c) || b.cone_corridor) return false;
  if (c.road->blocked && !c.road->on_arc) return true;    // 원호 추종 밖(차선 경로 등): 차로 기준 막힘 + 카메라 확인이면 기존과 같이 즉시 진입
  if (!(c.road->blocked || c.road->path_blocked) || !c.road->ok) return false;
  // (R3.1 path_blocked / R3.1b lane_blocked 통일) 코너 원호 추종 중 막힘: 지금 도로 모델로 회피 경로가 계획될 때만 진입.
  // 계획 불가(코너 도중 차선 모델과 차량 방향 불일치 -> vehicle_outside_corridor 등)면 진입하지 않고
  // advise_idle 감속(v_block) + 원호 추종 유지, 근접 정지는 SafetySupervisor (실차 run80_20261211_212459)
  AvoidPlan ap = gen_.planner.plan(c.road->frame, *c.pts, c.k, std::max(c.speed, .2), {});
  probe_t_ = c.t; probe_ok_ = ap.ok; probe_reason_ = ap.reason;
  return ap.ok;
}
void ObstacleMission::enter(const PlanContext& c, MissionBoard&) {
  gen_.reset(); done_ = false;
  // 차로 기준 막힘 없이 추종 경로 기준으로만 진입: 종료 판정(차로 기준)이 진입 직후 성립하지 않도록 막힘 위치까지 종료 보류
  exit_odo_ = !c.road->blocked && c.road->path_blocked && std::isfinite(c.road->path_block_s) ? c.odo + c.road->path_block_s : -1e18;
}
MissionResult ObstacleMission::update(const PlanContext& c, MissionBoard&, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Avoid; cap(p, m.v_obstacle, "obstacle");
  if (!gen_.ok) { cap(p, 0, "avoid_no_path"); p.info = "no safe avoid path: stop and replan"; }
  bool done = done_; done_ = false;
  if (done) { obs_odo_ = kNaN; obs_t_ = -1e18; block_t_ = c.t + m.obstacle_retry_s; p.path = PathRequest::Lane; return {MissionNext::Lane, "avoid_done"}; }
  return {};
}
void ObstacleMission::advise_idle(const PlanContext& c, const MissionBoard& b, MissionPlan& p) const {
  if ((c.road->blocked || c.road->path_blocked) && !confirmed(c)) cap(p, c_.mission.v_block, "lane_blocked_unconfirmed");   // 확인 전 감속
  else if (c.road->on_arc) {
    // (R3.1/R3.1b) 원호 추종 중 막힘 확인, 회피 경로 아직 없음: 감속 + 원호 유지 (원호가 끝나면 기존 차로 기준 진입 규칙).
    // 막힘 판정이 주기마다 깜빡여도 마지막 관측 후 obstacle_mem_s 동안 감속 유지 (실차 run80_20261211_212459 에서 lane_blocked 1/0 교대)
    const bool now = c.road->path_blocked || c.road->blocked;
    if (now) arc_block_t_ = c.t;
    if (c.t - arc_block_t_ <= c_.mission.obstacle_mem_s && !(probe_t_ == c.t && probe_ok_)) {
      cap(p, c_.mission.v_block, c.road->path_blocked && !c.road->blocked ? "path_blocked_no_plan" : "arc_blocked_no_plan");
      if (b.tel) b.tel->avoid_reason = probe_t_ == c.t ? "probe:" + probe_reason_ : std::string(now ? "probe:none" : "probe:hold");
    }
  } else arc_block_t_ = -1e18;
}
std::optional<ActivePath> ObstacleMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry& tel) {
  const LocalRoad& road = *c.road;
  if (!road.ok) tel.avoid_reason = "road_stale";
  std::optional<ActivePath> cand;
  if (auto w = gen_.step(road.frame, c, PathSource::Avoid, &tel.avoid_reason)) cand = make_path(*w, PathSource::Avoid, c);
  // 회피 종료: 자차 차로 전방 비어 있음(진입과 같은 막힘 판정 LocalRoad.blocked) + 차로 중심/평행 정렬
  if (road.ok && road.frame.center.size() > 1) {
    Projection pv = project(road.frame.center, {0, 0});
    if (!road.blocked && c.odo >= exit_odo_ && std::abs(pv.lateral - road.lane_d) < .05 && std::abs(wrap(-pv.heading)) < .05) done_ = true;
  }
  return cand;
}

// ================= Cones =================
ConeMission::ConeMission(const DriveConfig& c) : c_(c) { gen_.planner.cfg = c.avoid; gen_.planner.fp = c.fp; cones_.cfg = c.cone; }
void ConeMission::reset() { gen_.reset(); prior_.reset(); corridor_ = exit_ = false; passed0_ = 0; clear_odo_ = kNaN; odo0_ = 0; block_ = -1e18; }   // 콘 추적기(인식)는 유지
void ConeMission::perceive(const PlanContext& c, MissionBoard& b) {
  // 카메라 cone 지면점(촬영 시각 자세로 world 고정) + 스캔 군집 추적 -> 통로 기하
  const ConeConfig& cc = c_.cone; const Pose2& P = c.pose;
  if (c.new_signs) for (auto& d : c.new_signs->dets) {
    PoseSample ps;
    if (d.cls == "cone" && d.conf >= cc.auth_conf && std::isfinite(d.x) && std::isfinite(d.y) && c.hist->at(c.new_signs->stamp, ps) && ps.valid)
      auth_.push_back({c.new_signs->stamp, ps.pose.to_world({d.x, d.y})});
  }
  auth_.erase(std::remove_if(auth_.begin(), auth_.end(), [&](auto& a) { return c.t - a.first > cc.auth_age; }), auth_.end());
  if (c.scan && c.scan->stamp != scan_stamp_) {
    scan_stamp_ = c.scan->stamp; std::vector<Vec2> aw; for (auto& a : auth_) aw.push_back(a.second);
    cones_.update(cluster_scan(c.scan->pts, cc.link, 1), c.scan->pose, aw, P, c_.mission.rear_x);
  }
  const bool in_cones = c.last_path == PathRequest::Cones;
  if (!in_cones) { prior_.reset(); exit_ = false; }
  std::optional<ConeGeometry> prior_l;
  if (prior_) { const Pose2& w = prior_->first; Vec2 q = P.to_local({w.x, w.y}); double h = wrap(w.yaw - P.yaw);
    prior_l = ConeGeometry{h, -q.x * std::sin(h) + q.y * std::cos(h), prior_->second, false}; }
  Polyline cones_l = cones_.confirmed_local(P);
  std::optional<ConeGeometry> geo = cone_geometry(cones_l, in_cones, prior_l ? &*prior_l : nullptr);
  if (geo) { double nx = -std::sin(geo->heading), ny = std::cos(geo->heading); Vec2 w = P.to_world({geo->mid * nx, geo->mid * ny});
    prior_ = std::make_pair(Pose2{w.x, w.y, wrap(P.yaw + geo->heading)}, geo->width); if (b.tel) b.tel->cone_width = geo->width; }
  int ahead = 0; for (auto& q : cones_l) if (q.x > -.05 && q.x < 2.3) ++ahead;
  if (b.tel) { b.tel->cone_n = ahead; b.tel->cone_passed = cones_.passed(); }
  if (in_cones) {   // 완료: 진입 후 1개 이상 통과 + 전방 확정 콘 없음이 clear_m 지속 + 차선 관측 있음
    if (cones_.passed() > passed0_ && ahead == 0) { if (!std::isfinite(clear_odo_)) clear_odo_ = c.odo; }
    else clear_odo_ = kNaN;
    exit_ = std::isfinite(clear_odo_) && c.odo - clear_odo_ >= cc.clear_m && c.road->frame.center.size() > 1;
  }
  // 진입 후: 이번 적합 실패여도 직전 통로(world 고정)가 있고 전방 확정 콘이 남아 있으면 통로 유지 (마지막 한 쌍 구간)
  corridor_ = in_cones ? (geo.has_value() || (prior_ && ahead > 0)) : (geo && !geo->single_row);
  b.cone_corridor = corridor_;
}
bool ConeMission::trigger(const PlanContext& c, const MissionBoard& b) const { return b.cues.confirmed(c_.mission.cone_cues) && c.odo >= block_ && corridor_; }
void ConeMission::enter(const PlanContext& c, MissionBoard&) { gen_.reset(); passed0_ = cones_.passed(); clear_odo_ = kNaN; odo0_ = c.odo; }
MissionResult ConeMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Cones; cap(p, m.v_cone, "cones");
  if (!gen_.ok) cap(p, 0, "cone_no_path");
  if (exit_ || (!corridor_ && c.odo - odo0_ > m.cone_search_max_m)) {
    block_ = c.odo + m.cone_retry_m; b.cues.drop(m.cone_cues); p.path = PathRequest::Lane;
    return {MissionNext::Lane, exit_ ? "cone_exit" : "cone_not_found"};
  }
  return {};
}
std::optional<ActivePath> ConeMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry& tel) {
  const RoadFrame* rf = &c.road->frame; RoadFrame cone_road;
  if (prior_) {   // 두 콘 줄 = 주행 경계, 통로 중앙 = 기준선
    const Pose2& w = prior_->first; Vec2 q = c.pose.to_local({w.x, w.y}); Pose2 L{q.x, q.y, wrap(w.yaw - c.pose.yaw)};
    for (double u = -.6; u <= 2.8; u += .05) cone_road.center.push_back(L.to_world({u, 0}));
    cone_road.lanes = {0.}; cone_road.lane_width = prior_->second; cone_road.d_left = prior_->second / 2; cone_road.d_right = -prior_->second / 2;
    rf = &cone_road;
  } else if (!c.road->ok) tel.avoid_reason = "road_stale";
  if (auto w = gen_.step(*rf, c, PathSource::Cones, &tel.avoid_reason)) return make_path(*w, PathSource::Cones, c);
  return std::nullopt;
}

// ================= Branch =================
BranchMission::BranchMission(const DriveConfig& c) : c_(c) {}
void BranchMission::reset() { phase_ = "committed"; choice_ = 0; choice_why_.clear(); forget_fork(); veto_.clear(); veto_t_ = -1e18; veto_odo_ = 0; rejected_apex_ = kNaN; rejected_cam_ = false;
  cool_ = -1e18; commit_odo_ = exit_odo_ = 0; pair_n_ = 0; exit_ = false; }
void BranchMission::perceive(const PlanContext& c, MissionBoard&) {
  // 종료 판정: 진입 후 branch_min_m 이상 + 정상 차로쌍(간격 = 차로폭 ±0.08 m) 3프레임, 또는 branch_max_m 초과
  exit_ = false;
  if (c.last_path != PathRequest::Branch) return;
  if (c.new_lane) {
    const LaneFrame& f = *c.new_lane; bool pair = false;
    if (f.has_left && f.has_right) {
      auto med_y = [](const Polyline& l) { std::vector<double> v; for (auto& q : l) if (q.x > .45 && q.x < 1.1) v.push_back(q.y);
        if (v.size() < 3) return kNaN;
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
      double w = med_y(f.left) - med_y(f.right); pair = std::isfinite(w) && std::abs(w - c_.lane_width) <= .08;
    }
    pair_n_ = pair ? pair_n_ + 1 : 0;
  }
  double gone = c.odo - commit_odo_;
  // (R3.1d) 선택 차로 안쪽에 섬(V·역 V) 노란선이 보이는 동안은 종료 보류: 섬·합류부는 분기 기준선으로 주행, 섬이 끝난 뒤 정상 차선쌍으로 복귀
  if (c.new_lane && island_leg(*c.new_lane, side(), c_.lane_width)) pair_n_ = 0;
  exit_ = (gone >= c_.branch_min_m && pair_n_ >= 3) || gone >= c_.branch_max_m;
}
void BranchMission::observe(const PlanContext& c, MissionBoard& b) {
  const MissionConfig& m = c_.mission; const bool self = is_active(b, "BRANCH");
  // 1) 방향: A/B 표지판만. A·B 동시 확인이면 새 선택 안 함. 진입 후에는 변경 안 함
  std::string sa = b.cues.which(m.sign_a), sb = b.cues.which(m.sign_b);
  std::string sign = (!sa.empty() && !sb.empty()) ? "" : (!sa.empty() ? sa : sb);
  if (!sign.empty() && c.odo >= cool_ && !self) {
    char nw = has_cls(m.sign_a, sign) ? 'A' : 'B';
    if (nw != choice_) { choice_ = nw; choice_why_ = det_str(b.cues.dets(), {sign}); if (choice_why_.empty()) choice_why_ = sign; }
  }
  // 2) V: 기본 주행 중에만 감시. 거부 조건은 V 관측과 독립 (갈림길이 아닌 형상을 V 로 해석하지 않음)
  if (self) return;
  if (c.odo < cool_ || !is_active(b, "LANE")) { forget_fork(); return; }
  std::string veto;
  if (b.obstacle_scene) veto = "obstacle_scene";
  else if (b.obstacle_matched > 0) veto = "obstacle_match";
  if (!veto.empty()) { veto_t_ = c.t; veto_odo_ = c.odo; veto_ = veto; }
  const bool veto_mem = c.t - veto_t_ <= m.branch_veto_s && std::abs(c.odo - veto_odo_) <= m.branch_veto_m;
  if (std::isfinite(rejected_apex_) && c.odo > rejected_apex_ + .5) rejected_apex_ = kNaN;
  if (!c.new_lane) return;
  const LaneFrame& f = *c.new_lane; const double apex = f.odo + f.fork_x;
  // (R3.1d) 카메라 장애물 장면·매칭으로 거부된 꼭짓점은 A/B 방향이 확정되면 거부 기억 해제 (점선쌍 거부는 기존과 같이 유지)
  const bool same_rejected = std::isfinite(apex) && std::isfinite(rejected_apex_) && std::abs(apex - rejected_apex_) <= .30 && !(rejected_cam_ && choice_);
  // (R3.1d) 차로 막힘(lane_blocked)은 V 거부 조건에서 제외: 안전 판단은 trigger 의 분기 경로 충돌 검사가 담당
  //   (꼭짓점 위 표지판 기둥처럼 직진 차로 중앙의 물체가 V 를 영구 거부하던 문제, 실차 run80_20261212_003813)
  // (R3.1d) 점선쌍이 보여도 V 꼭짓점(노란선 최소 x 점)이 그 점선쌍 사이(자차 차로 안)에 관측되면 거부하지 않음
  //   (3차로 중앙 차로 갈림, 실차 run80_20261212_003813). 꼭짓점이 점선쌍 밖에서 관측되면 기존과 같이 거부,
  //   꼭짓점 노란선이 아직 안 보이면(시야 끝) 이 프레임은 V 판단 보류(누적·거부 없음)
  bool tip_seen = false, dash_out = false, dash_wait = false;
  if (std::isfinite(f.fork_x) && dash_pair(f.observed, c_.lane_width)) {
    const bool between = apex_between_dash_pair(f.observed, c_.lane_width, f.fork_x, &tip_seen);
    dash_out = !between && tip_seen; dash_wait = !between && !tip_seen;
  }
  const char* now_veto = veto_mem ? veto_.c_str() : same_rejected ? "same_apex_rejected"
                         : dash_out ? "dash_pair" : nullptr;
  if (now_veto) {
    // (R3.1d) 같은 꼭짓점 거부 기억 종류: 카메라 장애물 거부(rejected_cam_) 는 A/B 방향 확정 시 해제 -> 거부 기억(branch_veto_s/m) 만료 후
    //   같은 꼭짓점도 V 를 처음부터(fork_confirm 프레임) 다시 확인. 방향 미확정이면 기존과 같이 꼭짓점 통과까지 거부
    //   (장애물 구간 V 오인 후 꼭짓점 앞 정지 방지, test_branch fork_false_obstacle_entry). 진입 안전은 분기 경로 충돌 검사가 판단
    if (std::isfinite(apex)) {
      if (!same_rejected) { b.reason = std::string("fork_rejected:") + now_veto; rejected_cam_ = veto_mem; }
      rejected_apex_ = apex;
    }
    forget_fork(); return;
  }
  if (dash_wait) return;
  if (std::isfinite(f.fork_x)) { ++fork_n_; apex_odo_ = apex; }
  else if (!fork_confirmed() || c.odo > apex_odo_ + .5) forget_fork();   // 확정 V 는 꼭짓점이 시야(BEV 0.45 m) 밖으로 가까워져도 꼭짓점 통과 전까지 유지
}

std::optional<Polyline> BranchMission::branch_ref(const LaneFrame& f, int side) const {
  // (R3.1d) 분기 차로 기준선 (f 차량좌표). side: +1 좌(A) / -1 우(B)
  //   외곽 노란선 = 선택 방향으로 가장 바깥 노란 다리, V 경계선 = 나머지 노란 다리 중 선택 방향에 있고(s*y > -.15) 선택 방향으로 벌어지는 다리
  //   둘 다 -> pair_center / V 경계선만 -> 바깥쪽 차로폭/2 / 외곽선만 -> 안쪽 차로폭/2 / 노란선 없음 -> 기존(선택 방향 경계선 안쪽 차로폭/2)
  const int s = side > 0 ? 1 : -1; const double w = c_.lane_width;
  std::vector<Polyline> legs = yellow_legs(f);
  const Polyline *outer = outer_leg(legs, s), *leg = nullptr;
  for (auto& g : legs) {   // V 경계선: 섬 경계선 후보 중 선택 방향으로 벌어지는 다리, 가장 선택 방향 쪽
    if (!inner_leg_ok(g, outer, s) || s * (g.back().y - g.front().y) < -.03) continue;
    if (!leg || s * median_y(g) > s * median_y(*leg)) leg = &g;
  }
  Polyline q;
  if (leg && outer) q = s > 0 ? pair_center(*outer, *leg, w) : pair_center(*leg, *outer, w);
  if (!usable_path(q, .5, 6) && leg) q = inner_reference(*leg, -s, w / 2);
  if (!usable_path(q, .5, 6) && outer) q = inner_reference(*outer, s, w / 2);
  if (!usable_path(q, .5, 6)) {   // 기존 방식 (side <= 0 -> 오른쪽)
    const Polyline* edge = side > 0 ? (f.has_left ? &f.left : nullptr) : (f.has_right ? &f.right : nullptr);
    q = edge ? inner_reference(*edge, side > 0 ? 1 : -1, w / 2) : Polyline{};
  }
  if (!usable_path(q, .5, 6)) return std::nullopt;
  return q;
}
std::optional<Polyline> BranchMission::branch_path(const PlanContext& c, const Polyline* pts, double* s_first) const {
  // (R3.1d) 기준선(현재 차량좌표) + 기존 경로에서 hermite_bridge 연결. 연결 끝점은 기준선(관측) + 끝 접선 연장 .6 m 의 점, 가까운 점부터
  //   (기준선에 가장 빨리 합류 = V 섬 침범 최소; 곡률·곡률 변화율 한계는 hermite_bridge 검사). pts 가 있으면 기존 충돌 검사(path_blocked)를
  //   통과하는 첫 연결, 없으면 첫 연결 가능 경로
  if (s_first) *s_first = kNaN;
  if (!c.last_lane) return std::nullopt;
  auto r = branch_ref(*c.last_lane, side());
  if (!r) return std::nullopt;
  Polyline b = to_local(c.pose, to_world(c.last_lane->pose, *r));
  { size_t n = b.size(); Vec2 d = b[n - 1] - b[std::max<size_t>(0, n - 4)]; double L = norm(d);
    if (L > 1e-3) for (double e = .05; e <= .6 + 1e-9; e += .05) b.push_back(b[n - 1] + d * (e / L)); }
  Polyline a;
  if (c.active && c.active->world.size() > 1) a = to_local(c.pose, c.active->world);
  else if (c.last_lane->center.size() > 1) a = to_local(c.pose, to_world(c.last_lane->pose, c.last_lane->center));
  int i = -1; for (int k = 1; k + 1 < int(a.size()); ++k) if (a[k].x >= .06) { i = k; break; }
  if (i < 0) return std::nullopt;
  // 기존 경로가 차량 앞(BEV 시작 약 .5 m)부터 시작하면 차량 위치·방향(차량좌표 원점)에서 연결 시작: 횡이동을 앞당겨 꼭짓점 기둥·섬과 이격 확보.
  //   충돌 검사 구간은 기존과 같게 유지 (기존 경로 시작점부터 blocked_ahead: 연결 시작을 당겨도 검사 거리가 줄지 않도록)
  double ahead = c_.blocked_ahead;
  if (a[i].x > .20) { ahead += a[i].x; Polyline s{{-.05, 0.}, {.06, 0.}, {.12, 0.}}; for (auto& q : a) if (q.x > .30) s.push_back(q); a = s; i = 1; }
  std::optional<Polyline> first; double s_first0 = kNaN;
  for (int j = 1; j + 1 < int(b.size()); ++j) {
    if (b[j].x < a[i].x + .30) continue;
    for (double scale : {1., 1.15, .85}) {
      Polyline mid;
      if (!hermite_bridge(a, i, b, j, std::max(.10, c.speed), c_.arbiter.k_rate, scale, mid, 2.5)) continue;
      Polyline p(a.begin(), a.begin() + i); p.insert(p.end(), mid.begin(), mid.end()); p.insert(p.end(), b.begin() + j + 1, b.end());
      bool back = false; for (size_t q = 1; q < p.size(); ++q) if (p[q].x - p[q - 1].x < -.025) back = true;
      if (back || !usable_path(p, .5, 8)) continue;
      double sb = kNaN;
      if (!pts || !CorridorPlanner::path_blocked(p, *pts, ahead, c_.blocked_half, &sb)) return p;
      if (!first) { first = p; s_first0 = sb; }
      break;
    }
  }
  if (s_first) *s_first = s_first0;
  return first;
}
bool BranchMission::branch_clear(const PlanContext& c, double* s_first) const {
  // 분기 경로 생성 + 그 경로 기준 기존 충돌 검사(path_blocked, blocked_half 그대로). 막힌 첫 지점(s_first)은 안내용
  if (s_first) *s_first = kNaN;
  if (!c.last_lane || !c.pts) return false;
  double sb = kNaN;
  auto q = branch_path(c, c.pts, &sb);
  if (s_first) *s_first = sb;
  return q && !std::isfinite(sb);
}
bool BranchMission::trigger(const PlanContext& c, const MissionBoard&) const {
  // (R3.1d B안) V 확정 + 방향 확정 -> 분기 경로 생성 -> 그 경로 기준 기존 충돌 검사 통과 시 진입 (직진 차로 막힘 lane_blocked 는 사용하지 않음)
  return fork_confirmed() && choice_ && branch_clear(c);
}
void BranchMission::enter(const PlanContext& c, MissionBoard& b) {
  // (R3.1d) 종료 판정 거리(branch_min_m)는 꼭짓점부터: 꼭짓점 앞에서 진입하면 꼭짓점 전 차로쌍(점선쌍)으로 조기 종료하지 않도록
  phase_ = "committed"; commit_odo_ = std::isfinite(apex_odo_) ? std::max(c.odo, apex_odo_) : c.odo; pair_n_ = 0; forget_fork();
  b.reason = std::string("fork_and_sign ") + choice_ + " " + choice_why_;
}
void BranchMission::annotate(const PlanContext&, const MissionBoard&, MissionPlan& p) const {
  p.branch_side = side();
}
void BranchMission::advise_idle(const PlanContext& c, const MissionBoard&, MissionPlan& p) const {
  const MissionConfig& m = c_.mission;
  if (fork_n_ <= 0) return;
  cap(p, m.v_branch, "branch_approach");
  if (!fork_confirmed()) return;
  // (R3.1d B안) 방향 확정이어도 분기 경로가 막혀 있으면 방향 미확인과 같은 감속 -> 꼭짓점 앞 정지, 매 주기 재검사(trigger)
  double s_blk = kNaN;
  if (choice_) {
    if (branch_clear(c, &s_blk)) return;
    cap(p, m.v_branch_search, "branch_path_blocked");
    StopTarget st{true, apex_odo_ - m.front_x - m.branch_stop_gap, m.v_branch_search, false, "branch_path_blocked"};
    if (st.stop_odo - c.odo <= m.stop_coast_m) { st.hold = true; p.hold_brake = c.speed <= m.stopped_speed; }
    stop_at(p, st);
    char buf[96]; std::snprintf(buf, sizeof buf, "branch: %c path blocked s=%.2f, stop before apex and replan", choice_, s_blk); p.info = buf;
    return;
  }
  // 방향 미확인: 임의 선택 없이 감속 접근 -> 꼭짓점 앞 정지 -> 정지 상태에서 표지판 재탐색 (확인되면 trigger 로 진입)
  cap(p, m.v_branch_search, "branch_no_sign");
  StopTarget st{true, apex_odo_ - m.front_x - m.branch_stop_gap, m.v_branch_search, false, "branch_no_sign"};
  if (st.stop_odo - c.odo <= m.stop_coast_m) { st.hold = true; p.hold_brake = c.speed <= m.stopped_speed; }
  stop_at(p, st); p.info = "branch: fork confirmed, waiting A/B sign";
}
MissionResult BranchMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  if (phase_ == "committed") {
    p.path = PathRequest::Branch; cap(p, m.v_branch, "branch");
    if (exit_) { phase_ = "exit"; exit_odo_ = c.odo; b.reason = "branch_merge"; }
  }
  if (phase_ == "exit") {
    p.path = PathRequest::Lane; cap(p, m.v_branch, "branch_exit");
    if (c.odo - exit_odo_ >= .30) {
      cool_ = c.odo + m.branch_cooldown_m; choice_ = 0; choice_why_.clear(); b.cues.drop(cat_cls(m.sign_a, m.sign_b)); phase_ = "committed";
      return {MissionNext::Lane, "branch_done"};
    }
  }
  return {};
}
std::optional<ActivePath> BranchMission::propose(const PlanContext& c, const MissionPlan& p, PlanTelemetry&) {
  if (!c.last_lane || !c.new_lane) return std::nullopt;
  (void)p;   // 방향 = side() (annotate 의 branch_side 와 같은 값)
  auto q = branch_path(c, c.pts);   // (R3.1d) 분기 기준선 + 기존 경로 연결 (진입 검사와 같은 생성)
  if (!q) return std::nullopt;
  return make_path(to_world(c.pose, *q), PathSource::Branch, c);
}
bool BranchMission::keep(const PlanContext& c, const MissionPlan&, ActivePath& cur) const {
  return cur.world.size() > 1 && path_ahead(cur, c.pose) >= .25 && c.t - cur.stamp <= c_.lane_hold_s;
}

// ================= Parking =================
ParkingMission::ParkingMission(const DriveConfig& c) : c_(c) {}
void ParkingMission::reset() { seen_ = false; step_ = 0; step_odo0_ = 0; pause_t_ = kNaN; }
void ParkingMission::observe(const PlanContext&, MissionBoard& b) {
  const MissionConfig& m = c_.mission; seen_ = false;
  if (b.cues.confirmed(m.parking_cues))
    for (auto& d : b.cues.dets()) if (has_cls(m.parking_cues, d.cls) && std::isfinite(d.x) && d.x <= m.parking_trigger_x && d.conf >= m.min_conf) seen_ = true;
}
void ParkingMission::enter(const PlanContext& c, MissionBoard&) { step_ = 0; step_odo0_ = c.odo; pause_t_ = kNaN; }
MissionResult ParkingMission::update(const PlanContext& c, MissionBoard&, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Parking;
  if (step_ >= m.parking_steps.size()) return {MissionNext::Done, "parking_done"};
  auto st = m.parking_steps[step_]; p.steer_override_us = int(st[0]);
  if (std::isfinite(pause_t_)) {
    cap(p, 0, "parking_pause"); p.hold_brake = true;
    if (c.t - pause_t_ >= .5 && c.speed <= m.stopped_speed) { pause_t_ = kNaN; ++step_; step_odo0_ = c.odo; }
    return {};
  }
  double fx = kInf; const double half = c_.fp.half;   // 전진 단계: 차폭 띠 전방 최근접 점
  for (auto& q : *c.pts) if (q.x > 0 && std::abs(q.y) <= half + .03) fx = std::min(fx, q.x);
  bool done = std::abs(c.odo - step_odo0_) >= std::abs(st[2]);
  if (st[1] > 0 && std::isfinite(fx) && fx < m.front_x + m.parking_front_stop_m) done = true;
  if (done) { cap(p, 0, "parking_step_done"); p.hold_brake = st[1] > 0; pause_t_ = c.t; }
  else { p.v_cap = st[1]; p.cap_source = "parking_step"; }   // 후진(음수) 허용: 주차 단계만 (안전검사·속도계획은 공통)
  return {};
}
}  // namespace tt02
