#include "tt02_core/trajectory_planner.hpp"
#include "tt02_core/g2_join.hpp"
#include "tt02_core/tracking.hpp"

namespace tt02 {
std::optional<Polyline> TrajectoryCache::step(const RoadFrame& road, const PlanContext& c, PathSource src,
                                              std::string* reason, double limit, const AvoidPlan* prepared) {
  const Pose2& P = c.pose;
  rf = road;
  const ActivePath* prev = c.active && c.active->source == src && c.active->world.size() > 3 ? c.active : nullptr;
  // (R4.0d) 유지 중인 경로가 없으면(경로 상실 후 등) 위반 연속 수를 새 경로로 넘기지 않음: 남은 값 때문에 새 경로가 첫 경계
  //   위반 프레임에서 바로 폐기되어 keep_noise_n 잡음 억제가 꺼지던 결함(044452). 경로 교체 시에는 기존 동작 유지
  //   (교체마다 초기화하면 test_obstacle servo_combined 통과 횡위치 .45 초과).
  if (!prev) edge_n_ = end_n_ = 0;
  if (rf.center.size() < 2) {
    ok = false;
    return std::nullopt;
  }
  speed = prev ? prev->speed_limit : kInf;
  bool verified = false;
  Polyline lp;
  if (prev) {  // 기존 경로 우선 유지 판정
    const AvoidConfig& k = planner.cfg;
    lp = to_local(P, prev->world);
    const double ahead = length(lp) - project(lp, {}).station;
    std::string why;
    double mc = kInf;
    // The .20 m lattice tracker padding is not an executable path.
    const bool short_avoid = src == PathSource::Avoid && rf.camera && !rf.goal_hard &&
                             prev->lattice && length(lp) < k.horizon - .05;
    const double verify_ahead = prev->lattice ?
        std::max(0., ahead - (src == PathSource::Avoid && rf.camera ? .20 : 0.)) :
        std::max(.5, ahead - .45);
    const double v = std::max(0., std::max(c.speed, std::min(speed, limit)));
    const double keep_distance = short_avoid ? std::min(k.keep_ahead, std::max(.60,
        v * (safety.latency + .15) + v*v/(2*std::max(.01, safety.decel)) + safety.buffer + .40))
        : k.keep_ahead;
    verified = lp.size() > 5 &&
               planner.verify(rf, lp, *c.pts, c.k, c.speed, verify_ahead, &mc,
                              &why, &extra, prev->lattice, std::min(speed, limit));  // 검증: 섬 경계 = 경계선
    const bool edge_bad = !verified && why == "road_edge";
    bool end_bad = false;
    if (std::isfinite(rf.goal)) {  // (R3.1h) 목표 적합성: 경로 끝이 목표 영역 밖이면 재계획 (직전 계획이 도달 불가면
                                   // .20 m 주행마다만 재평가)
      Projection pe = rf.coordinate(lp.back());
      end_bad = std::abs(pe.lateral - rf.goal) > std::max(.03, rf.lane_width / 2 - planner.fp.half - k.edge_margin) &&
                !(goal_state == 3 && c.odo - goal_odo_ < .20);
    } else if (!rf.lanes.empty()) {  // 경로 끝 = 차로 중심 정렬
      Projection pe = rf.coordinate(lp.back());
      double b = kInf;
      for (double l : rf.lanes) b = std::min(b, std::abs(pe.lateral - l));
      end_bad = b > k.keep_end_tol;
    }
    // A free-space obstacle plan need not end on a reference-based slot.
    // The subsequent lane handoff still runs its independent validation.
    const bool free_avoid = src == PathSource::Avoid && rf.camera && !std::isfinite(rf.goal) &&
        extra.empty() && track_layout(rf.lines,rf.lane_width).usable();
    if (short_avoid || free_avoid) end_bad = false;
    if (rf.goal_hard && end_bad) verified = false;
    if (c.new_lane) {
      edge_n_ = edge_bad ? edge_n_ + 1 : 0;
      end_n_ = end_bad ? end_n_ + 1 : 0;
    }
    const char* replan = nullptr;
    if (!verified && (!edge_bad || rf.goal_hard))
      replan = "replan_unsafe";  // 충돌·추종 실패: 즉시
    else if (mc < k.keep_clear)
      replan = "replan_clearance";  // 근접 장애물: 즉시
    else if (ahead < keep_distance)
      replan = "replan_ahead";
    else if (edge_n_ >= k.keep_noise_n)
      replan = "replan_road_edge";  // 경계 위반 연속 확인
    else if (end_n_ >= k.keep_noise_n)
      replan = "replan_end_align";
    if (!replan) {  // 경계 위반이 연속 확인 전이어도 충돌·추종 검증은 통과한 상태 (verify 는 충돌 검사 후 경계 검사)
      ok = true;
      last = "kept";
      if (reason) *reason = "kept";
      return std::nullopt;
    }
    last = replan;
  }
  std::vector<Vec2> prev_sd;  // 확정 경로를 현재 도로좌표 (s,d) 로 -> 경로 연속성 비용
  const Polyline* previous_xy = prev && src == PathSource::Avoid ? &lp : nullptr;
  if (prev && !previous_xy) {
    Projection pv = rf.coordinate({0, 0});
    for (auto& q : lp) {
      Projection pr = rf.coordinate(q);
      prev_sd.push_back({pr.station - pv.station, pr.lateral});
    }
  }
  AvoidPlan ap = prepared ? *prepared : planner.plan(rf, *c.pts, c.k, c.speed, prev_sd, limit, &extra, c.previous_cmd, previous_xy);
  if (reason) *reason = ap.reason + (ap.detail.empty() ? "" : " " + ap.detail);
  goal_state = ap.goal_state;
  if (goal_state == 3) goal_odo_ = c.odo;
  if (ap.ok) {
    speed = ap.speed;
    ok = true;
    if (!prev) last = "new";
    return to_world(P, ap.path);
  }
  last = "fail";
  // Same scan, pose, target speed and body. Reuse this tick's check only.
  ok = verified;
  if (ok && reason) *reason = "verified_previous:" + ap.reason + (ap.detail.empty() ? "" : " " + ap.detail);
  return std::nullopt;
}

namespace {
double shape_block(const Polyline& p, const Polyline& pts, const Polyline* lines, const Footprint& fp, double margin,
                   double line_in, double dist) {
  std::vector<Pose2> poses;
  const double s0 = project(p, {0, 0}).station;
  double s = 0, L = 0;
  for (size_t i = 1; i < p.size(); ++i) {
    s += norm(p[i] - p[i - 1]);
    if (s < s0) continue;
    if (s - s0 > dist) break;
    if (!poses.empty()) L += std::hypot(p[i].x - poses.back().x, p[i].y - poses.back().y);
    poses.push_back({p[i].x, p[i].y, std::atan2(p[i].y - p[i - 1].y, p[i].x - p[i - 1].x)});
  }
  if (poses.size() < 2 || (pts.empty() && (!lines || lines->empty()))) return kInf;
  const double f = LatticeSearch::cons_free(poses, pts, lines, fp, margin, line_in);
  return f < L - 1e-6 ? f : kInf;
}
}  // namespace
std::optional<Polyline> TrajectoryPlanner::connect(const DriveConfig& c_, const Polyline& isl, const PlanContext& c,
                                                   Polyline b, const Polyline* pts, double* s_first) {
  // 기준선 b(현재 차량좌표) + 끝 접선 연장 .6 m. 기존 경로에서 hermite_bridge 연결(곡률·곡률 변화율 검사), 연결 끝점은
  // 가까운 점부터.
  //   pts 가 있으면 기존 충돌 검사(path_blocked)를 통과하는 첫 연결, 없으면 첫 연결 가능 경로
  if (s_first) *s_first = kNaN;
  if (!c.last_lane || b.size() < 4) return std::nullopt;
  {
    size_t n = b.size();
    Vec2 d = b[n - 1] - b[n - 4];
    double L = norm(d);
    if (L > 1e-3)
      for (double e = .05; e <= .6 + 1e-9; e += .05) b.push_back(b[n - 1] + d * (e / L));
  }
  Polyline a;
  if (c.active && c.active->world.size() > 1)
    a = to_local(c.pose, c.active->world);
  else if (c.last_lane->center.size() > 1)
    a = to_local(c.pose, to_world(c.last_lane->pose, c.last_lane->center));
  int i = -1;
  for (int k = 1; k + 1 < int(a.size()); ++k)
    if (a[k].x >= .06) {
      i = k;
      break;
    }
  if (i < 0) return std::nullopt;
  // 기존 경로가 차량 앞(BEV 시작 약 .5 m)부터 시작하면 차량 위치·방향(차량좌표 원점)에서 연결 시작: 횡이동을 앞당겨
  // 꼭짓점 기둥·섬과 이격 확보.
  //   충돌 검사 구간은 기존과 같게 유지 (기존 경로 시작점부터 blocked_ahead: 연결 시작을 당겨도 검사 거리가 줄지
  //   않도록)
  double ahead = c_.blocked_ahead;
  if (a[i].x > .20) {
    ahead += a[i].x;
    Polyline s{{-.05, 0.}, {.06, 0.}, {.12, 0.}};
    for (auto& q : a)
      if (q.x > .30) s.push_back(q);
    a = s;
    i = 1;
  }
  double s_first0 = kNaN;
  for (int j = 1; j + 1 < int(b.size()); ++j) {
    if (b[j].x < a[i].x + .30) continue;
    for (double scale : {1., 1.15, .85}) {
      Polyline mid;
      if (!hermite_bridge(a, i, b, j, std::max(.10, c.speed), c_.arbiter.k_rate, scale, mid, 2.5)) continue;
      Polyline p(a.begin(), a.begin() + i);
      p.insert(p.end(), mid.begin(), mid.end());
      p.insert(p.end(), b.begin() + j + 1, b.end());
      bool back = false;
      for (size_t q = 1; q < p.size(); ++q)
        if (p[q].x - p[q - 1].x < -.025) back = true;
      if (back || !usable_path(p, .5, 8)) continue;
      // (R3.1h) 공통 제약(LiDAR + 섬 경계) 차체 영역 검사 통과 연결만 반환 (막힌 연결은 반환하지 않음, 첫 막힘 거리만
      // 기록)
      const double sb =
          pts ? shape_block(p, *pts, &isl, c_.fp, c_.avoid.margin, c_.avoid.edge_margin + .01, ahead) : kInf;
      if (!std::isfinite(sb)) return p;
      if (!std::isfinite(s_first0)) s_first0 = sb;
      break;
    }
  }
  if (s_first) *s_first = s_first0;
  return std::nullopt;
}

namespace {
double track_k(const Polyline& local, double v) {  // 현재 자세에서의 조향명령 곡률 (실제 추종 법칙)
  Reference r;
  TrackCmd tc;
  if (!r.build(local) || !geometric_track(r, v, Pose2{}, nullptr, tc)) return kNaN;
  return tc.k;
}
// 추종 가능성·조향 전환: 현재 적용 곡률에서 실제 추종 법칙 + 조향 응답 + 운동학 rollout.
// 경로 이탈이 시작 횡오차 + dev 를 넘지 않아야 함 (곡률 한계 초과·급격한 조향 전환이면 이탈이 커짐)
bool trackable(const Polyline& local, double v, double k0, double dist, double dev, double* worst) {
  Reference r;
  if (!r.build(local)) return false;
  std::vector<Pose2> poses;
  const double L = std::min(dist, r.end() - .10);
  if (L < .20 || !rollout(r, nullptr, Pose2{}, k0, v, L, SteerModel{}, poses) || poses.size() < 2) return false;
  const double e0 = std::abs(project(local, {0, 0}).lateral);
  double w = 0;
  for (auto& p : poses) w = std::max(w, std::abs(project(local, {p.x, p.y}).lateral) - e0);
  if (worst) *worst = w;
  return w <= dev;
}
}  // namespace

TrajectoryResult TrajectoryPlanner::decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur,
                                           const std::optional<ActivePath>& cand, const PathMission* provider) {
  TrajectoryResult r;
  r.next = cur;
  auto approve = [&](ActivePath p, const char* how) {
    r.next = std::move(p);
    r.next.seq = ++seq_;
    r.ok = r.approved = true;
    r.how = how;
    return r;
  };
  const double v = clip(std::max(c.speed, plan.v_cap), .10, 1.0);
  // 신규 경로 승인 전 검증: 미션 안전 검증(장애물·경계) + 추종 가능성·조향 전환. 원호(코너)는 LaneFollow 원호 규칙으로
  // 승인
  auto valid_new = [&](const ActivePath& p) {
    if (p.arc) return true;
    Polyline l = to_local(c.pose, p.world);
    if (provider && !provider->verify(c, plan, l)) {
      r.reject = "verify";
      return false;
    }
    if (!trackable(l, v, c.k, cfg.track_check_m, cfg.track_dev, &r.dev)) {
      r.reject = "track";
      return false;
    }
    return true;
  };
  // 신규 후보가 검증 실패: 기존 경로가 미션 유지 조건을 만족하면 유지, 아니면 경로 없음 (정지)
  auto approve_checked = [&](const ActivePath& p, const char* how) {
    if (valid_new(p)) return approve(p, how);
    r.next = cur;
    r.ok = provider && cur.world.size() > 1 && provider->keep(c, plan, r.next) &&
           provider->verify(c, plan, to_local(c.pose, r.next.world));
    r.how = r.ok ? "new_rejected_kept" : "new_rejected_stop";
    return r;
  };
  if (!cand || path_ahead(*cand, c.pose) < .40) {
    if (provider) {
      r.ok = provider->keep(c, plan, r.next);
      r.how = r.ok ? "keep" : "none";
    } else {
      r.ok = plan.path == PathRequest::Parking || plan.path == PathRequest::None;
      r.how = "open_loop";
    }  // 개루프 조향 / 정지
    return r;
  }
  const bool same = provider && cur.source == cand->source && !cur.arc && !cand->arc && cur.world.size() > 5 &&
                    c.t - cur.stamp >= 0 && c.t - cur.stamp <= cfg.equiv_age &&
                    std::abs(c.odo - cur.odo) <= cfg.equiv_m;
  if (!same) return approve_checked(*cand, "new");
  Polyline lo = to_local(c.pose, cur.world), ln = to_local(c.pose, cand->world);
  Overlap ov;
  if (!path_overlap(lo, ln, ov, 0., cfg.near_x) || ov.x.back() - ov.x.front() < cfg.overlap_min)
    return approve_checked(*cand, "new");
  double diff = 0;
  for (size_t i = 0; i < ov.x.size(); ++i) diff = std::max(diff, std::abs(ov.ya[i] - ov.yb[i]));
  // a) 동등 후보: 기존 경로가 새 후보만큼 앞을 덮고, 미션 검증을 통과하면 유지
  const double end_o = lo.empty() ? 0 : lo.back().x, end_n = ln.empty() ? 0 : ln.back().x;
  if (diff <= cfg.equiv_tol && end_o >= std::min(end_n, cfg.near_x) - .05 && path_ahead(cur, c.pose) >= .40 &&
      provider->verify(c, plan, lo)) {
    r.ok = true;
    r.how = "equivalent_kept";
    return r;
  }
  // b) 같은 통로 G2 연결
  if (diff > cfg.corridor_tol || diff < .025 || !provider->blend_ok(c, plan, cur)) return approve_checked(*cand, "new");
  const double k_cur = track_k(lo, v), k_new = track_k(ln, v);
  if (!std::isfinite(k_cur) || !std::isfinite(k_new) || std::abs(k_new - k_cur) < cfg.blend_dk)
    return approve_checked(*cand, "new");
  for (const Polyline& q : g2_candidates(lo, ln, v, cfg.k_rate, nullptr, nullptr, 3)) {
    double kq = track_k(q, v);
    if (!std::isfinite(kq) || std::abs(kq - k_cur) + cfg.blend_gain >= std::abs(k_new - k_cur)) continue;  // 실익 없음
    Overlap a;
    double far = 0;  // 연결 경로가 새 경로 통로에 속하는지 (근거리 이후 공통구간)
    if (!path_overlap(q, ln, a)) continue;
    for (size_t i = 0; i < a.x.size(); ++i) far = std::max(far, std::abs(a.ya[i] - a.yb[i]));
    if (far > cfg.corridor_tol || !provider->verify(c, plan, q)) continue;
    ActivePath p = *cand;
    p.world = to_world(c.pose, q);
    return approve(std::move(p), "g2_bridge");
  }
  // G2 연결 실패: 같은 통로이고 기존 경로가 여전히 유효(미션 검증 + 전방 .40 m)하면 유지 (equiv_age/equiv_m 창 안에서만
  // -> 이후 신규 검토)
  if (path_ahead(cur, c.pose) >= .40 && provider->verify(c, plan, lo)) {
    r.ok = true;
    r.how = "g2_fail_kept";
    return r;
  }
  return approve_checked(*cand, "new");
}
TrajectoryPlanner::TrajectoryPlanner(const DriveConfig& c) : cfg(c.arbiter), config_(c) {
  cache_.planner.cfg = c.avoid;
  cache_.planner.fp = c.fp;
  cache_.planner.cfg.margin = c.safety.margin;
  cache_.safety = c.safety;
}
void TrajectoryPlanner::reset() {
  last_blind_scan_ = -kInf;
  branch_t_ = kNaN;
  branch_link_.reset();
  source_ = PathSource::None;
  prepared_.reset();
  cache_.reset();
}
bool TrajectoryPlanner::preview_branch(const PlanContext& c, const Polyline& reference, const Polyline& island,
                                       double* blocked) {
  if (branch_t_ != c.t) {
    branch_t_ = c.t;
    branch_link_ = connect(config_, island, c, reference, c.pts, &branch_block_);
  }
  if (blocked) *blocked = branch_block_;
  return branch_link_.has_value();
}
bool TrajectoryPlanner::preview(const PlanContext& c, const RoadFrame& road, const Polyline& lines,
                                std::string& reason) {
  prepared_.reset();
  if (c.road && (!c.road->stable || (c.active && c.active->arc && std::abs(c.road->heading) > .60))) {
    reason = "unstable_road";
    return false;
  }
  prepared_t_ = c.t;
  prepared_ = cache_.planner.plan(road, *c.pts, c.k, c.speed, {}, config_.mission.v_obstacle, &lines, c.previous_cmd);
  reason = prepared_->reason + (prepared_->detail.empty() ? "" : " " + prepared_->detail);
  return prepared_->ok;
}
TrajectoryResult TrajectoryPlanner::plan(const PlanContext& c, MissionPlan& mission, PlanTelemetry& tel,
                                         PathMission* provider) {
  const ActivePath& cur = *c.active;
  if (!provider) return decide(c, mission, cur, {}, nullptr);
  TrajectoryGoal g = provider->goal(c);
  if (source_ != g.source) {
    cache_.reset();
    source_ = g.source;
  }
  const auto& k = config_;
  if (g.search && c.road && c.road->expired) {
    // (R4.1) 차로 구성(안내선) 확정 대기와 안전 판정 분리: 도로 영역은 경계 지도 격자로 매 주기 판정하므로
    //   최신(미확정) 안내선이 있으면 같은 탐색·검증으로 계속하고 속도만 v_block 로 제한. 안내선·격자가 없으면 제동
    if (g.road.camera && g.road.center.size() > 1 && g.road.mask && c.road->scan_fresh) {
      tel.avoid_reason = "road_unconfirmed";
      cap(mission, k.mission.v_block, "road_unconfirmed");
    } else {
      tel.avoid_reason = "road_expired";
      mission.hold_brake = true;
      return {};
    }
  }
  if (g.search && c.road && !c.road->scan_fresh) {
    tel.avoid_reason = "scan_unavailable";
    return {};
  }
  // Return to the observed route only if the same motion can safely continue.
  // A different forward target is connected from the current state instead.
  // A held road may support continued search, but cannot validate a return
  // to the rejected camera frame.
  if (g.resume && g.reference && c.scan && c.road && c.road->ok && c.road->scan_fresh &&
      (!g.search || c.road->stable)) {
    auto local = to_local(c.pose, *g.reference);
    bool aligned = std::abs(project(local, {}).lateral) < cfg.corridor_tol;
    if (g.source == PathSource::Branch) {
      Overlap ov;
      aligned = path_overlap(to_local(c.pose, cur.world), local, ov, 0., cfg.near_x) &&
                ov.x.back() - ov.x.front() >= cfg.overlap_min;
      if (aligned)
        for (size_t i = 0; i < ov.x.size(); ++i)
          if (std::abs(ov.ya[i] - ov.yb[i]) > cfg.corridor_tol) aligned = false;
    }
    Polyline obs = *c.pts;
    obs.insert(obs.end(), g.remembered.begin(), g.remembered.end());
    double mc;
    if (aligned && length(local) - project(local, {}).station >= cfg.track_check_m &&
        !std::isfinite(
            shape_block(local, obs, &g.lines, k.fp, k.avoid.margin, cache_.planner.line_in(), k.blocked_ahead)) &&
        cache_.planner.verify({}, local, obs, c.k, c.speed, k.blocked_ahead, &mc, nullptr, &g.lines)) {
      auto ref = make_path(*g.reference, g.arc ? PathSource::Arc : PathSource::Lane, c, g.arc);
      return decide(c, mission, cur, ref, provider);
    }
  }
  if (g.search) {
    if (c.road && !g.road.mask) { g.road.lines = c.road->frame.lines; g.road.mask = c.road->frame.mask; }  // 콘 통로: 노란선 도색 제약
    cache_.extra = g.lines;
    double limit = g.source == PathSource::Cones ? k.mission.v_cone : k.mission.v_obstacle;
    if (mission.v_cap > 0) limit = std::min(limit, mission.v_cap);
    const auto* probe =
        g.source == PathSource::Avoid && prepared_t_ == c.t && prepared_ && prepared_->ok && prepared_->speed <= limit
            ? &*prepared_
            : nullptr;
    auto w = cache_.step(g.road, c, g.source, &tel.avoid_reason, limit, probe);
    prepared_.reset();
    TrajectoryResult r;
    if (w) {
      r.next = make_path(std::move(*w), g.source, c);
      r.next.lattice = true;
      r.next.speed_limit = cache_.speed;
      r.next.seq = ++seq_;
      r.how = "lattice";
      r.approved = r.ok = true;
    } else if (cache_.ok && cur.source == g.source && path_ahead(cur, c.pose) > .40) {
      r.next = cur;
      r.ok = true;
      r.how = "keep";
    } else {
      r.reject = "no_verified_trajectory";
    }
    if (r.ok) cap(mission, r.next.speed_limit, "trajectory");
    return r;
  }
  std::optional<ActivePath> nominal;
  if (g.reference) {
    if (g.source == PathSource::Branch) {
      auto q = branch_t_ == c.t && !g.resume ? branch_link_
                                             : connect(k, g.lines, c, to_local(c.pose, *g.reference), c.pts, nullptr);
      if (q) nominal = make_path(to_world(c.pose, *q), g.source, c);
    } else
      nominal = make_path(*g.reference, g.source, c, g.arc);
  }
  return decide(c, mission, cur, nominal, provider);
}
// Keep the long candidate for replanning. Authorize motion only over the
// observed prefix, including the next 20 Hz planning interval in the delay.
void TrajectoryPlanner::limit_execution(const PlanContext& c, const ActivePath& path, MissionPlan& p) {
  if (p.v_cap <= 0 || !c.road || p.steer_override_us) return;
  if (c.road->held && path.lattice) cap(p, config_.mission.v_block, "road_hold");
  if (!c.scan || !c.road->scan_fresh || c.scan->rays.empty()) {
    if (path.lattice) {
      cap(p, 0, "missing_scan");
      p.hold_brake = true;
    }
    return;
  }
  const auto& s = config_.safety;
  const double brake_delay = s.latency + .05;
  // Reserve another scan interval for target speed. A speed at the exact
  // emergency threshold would trigger repeated brake pulses between scans.
  const double delay = brake_delay + .10;
  auto stop = [&](double v, double lag) { return v*lag + v*v/(2*s.decel) + s.buffer; };
  const double need = stop(std::max(c.speed,p.v_cap), delay);
  Reference ref;
  ref.lattice = path.lattice;
  std::optional<ArcModel> arc;
  if (path.arc) arc = path.arc->moved(c.pose);
  bool built = ref.build(to_local(c.pose,path.world));
  std::vector<Pose2> poses;
  double room = 0, vis_room = kInf, path_room = kInf, road_room = kInf, edge_room = kInf, lidar_room = kInf;
  if ((built || arc) && rollout(ref,arc ? &*arc : nullptr,{},c.k,std::max(.05,c.speed),
                                std::min(s.horizon,need+.04),cache_.planner.sm,poses,1./kSteerRate,p.v_cap)) {
    vis_room = LocalScene::visible(*c.scan,c.pose,poses,config_.fp,s.margin,
                                 c.road->previous_scan ? &*c.road->previous_scan : nullptr, c.speed <= .05);
    const RoadFrame& frame = c.road->expired ? c.road->unconfirmed : c.road->frame;
    const auto& road = path.source == PathSource::Cones ? cache_.rf : frame;
    if (path.lattice) {
      path_room = path_ahead(path, c.pose) - .20;
      if (road.camera) road_room = cache_.planner.supported(road, poses);
    }
    // Ordinary lane tracking (Arc/Lane/Hold) may touch yellow paint.
    // Stop on measured rear-axle departure, not footprint overlap.
    // Camera lattice already checks the identical mask in supported();
    // keep paint checks for noncamera mission corridors and branch paths.
    const bool ordinary_lane = p.path == PathRequest::Lane && !path.lattice &&
        (path.source == PathSource::Arc || path.source == PathSource::Lane || path.source == PathSource::Hold);
    if (ordinary_lane) edge_room = cache_.planner.edge_free(frame, poses, false);
    else if (!path.lattice || !road.camera) edge_room = cache_.planner.edge_free(frame, poses);
    lidar_room = SafetySupervisor::free_distance(poses,c.road->occupied,config_.fp,s.margin,nullptr);
    room = std::min({vis_room, path_room, road_room, edge_room, lidar_room});
  }
  // After a visibility stop, do not pulse launch on a recovery shorter
  // than the reaction interval. Only real scan time advances this gate.
  const bool unsafe = room <= stop(std::max(0.,c.speed), brake_delay);
  // Record the individual limiting distances without changing CSV schema.
  if (unsafe || room < need) {
    p.info += " lim_vis=" + std::to_string(vis_room) + " lim_path=" + std::to_string(path_room) +
              " lim_road=" + std::to_string(road_room) + " lim_edge=" + std::to_string(edge_room) +
              " lim_lidar=" + std::to_string(lidar_room) + " lim_room=" + std::to_string(room);
  }
  if (unsafe) last_blind_scan_ = c.scan->stamp;
  if (unsafe || (c.speed <= .05 && c.scan->stamp-last_blind_scan_ < brake_delay)) {
    cap(p,0,unsafe ? "visibility_stop" : "visibility_recovery");
    p.hold_brake = true;
  } else if (room < need) {
    const double a = s.decel;
    cap(p,std::sqrt(a*a*delay*delay + 2*a*(room-s.buffer))-a*delay,"visibility");
  }
}
}  // namespace tt02
