// 공통 플랫폼 일부(LocalRoad, CueFilter, CorridorPath) + MissionManager.
#include <cstring>
#include "tt02_core/fork.hpp"
#include "tt02_core/missions.hpp"

namespace tt02 {
const char* to_string(PathSource s) {
  switch (s) { case PathSource::Lane: return "lane"; case PathSource::Arc: return "arc"; case PathSource::Hold: return "hold";
    case PathSource::Avoid: return "avoid"; case PathSource::Cones: return "cones"; case PathSource::Branch: return "branch";
    case PathSource::Parking: return "parking"; default: return "none"; }
}

// ---------------- LocalRoad ----------------
namespace {
// 인식 프레임 -> 현재 차량좌표 도로 모델 (최신 관측 1프레임, 장거리 world 지도 사용 안 함)
RoadFrame road_from_lane(const LaneFrame& f, const Pose2& now, double lane_width) {
  RoadFrame r; r.lane_width = lane_width;
  Polyline ctr = smooth_path(f.center);   // 인식 점 잡음 제거 (곡률 보존 국부 2차 회귀): 계획 기준선
  if (ctr.size() < 2) return r;
  // 중심선을 차량 뒤 0.4 m 까지 접선 연장
  Vec2 a = ctr[0], b = ctr[std::min<size_t>(3, ctr.size() - 1)]; Vec2 t = b - a; double L = norm(t);
  if (L > 1e-6) { t = t * (1 / L); Polyline ext; for (double u = .40 + a.x; u > .02; u -= .05) ext.push_back(a - t * u); ext.insert(ext.end(), ctr.begin(), ctr.end()); ctr = ext; }
  r.center = to_local(now, to_world(f.pose, ctr));
  // 관측 차선의 횡위치 (촬영 좌표에서 계산: 형상 동일)
  std::vector<std::pair<double, int>> offs;   // (횡위치, 경계 근거: 1 노란선 / 0 흰 점선 / -1 미상)
  auto line_off = [&](const Polyline& ln) {
    std::vector<double> v; for (auto& p : ln) if (p.x > .45 && p.x < 1.3) { Projection q = project(f.center.size() > 1 ? ctr : f.center, p); v.push_back(q.lateral); }
    if (v.size() < 3) return kNaN;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  for (auto& o : f.observed) { double d = line_off(o.xy); if (std::isfinite(d)) offs.push_back({d, o.kind == 'Y' ? 1 : 0}); }
  // 자차 차로 경계가 흰 점선(yellow == 0)이면 그 너머는 차로 (점선 = 차로 구분선). 노란선·미상(-1)은 경계로만 사용 (보수적)
  const double ol = f.has_left ? line_off(f.left) : kNaN, orr = f.has_right ? line_off(f.right) : kNaN;
  if (std::isfinite(ol)) offs.push_back({f.left_yellow == 0 ? ol + lane_width : ol, f.left_yellow});
  if (std::isfinite(orr)) offs.push_back({f.right_yellow == 0 ? orr - lane_width : orr, f.right_yellow});
  double dl = lane_width / 2, dr = -lane_width / 2;
  for (auto& o : offs) { dl = std::max(dl, o.first); dr = std::min(dr, o.first); }
  // (R3.1h) 바깥 경계 근거: 경계(.08 m 이내)에 노란선 관측이 있으면 1, 관측선만 있으면 0, 관측 없음 -1 (목표 차로 도달의 긍정 근거)
  for (auto& o : offs) {
    if (o.first >= dl - .08) r.edge_left = std::max(r.edge_left, o.second == 1 ? 1 : 0);
    if (o.first <= dr + .08) r.edge_right = std::max(r.edge_right, o.second == 1 ? 1 : 0);
  }
  r.d_left = dl; r.d_right = dr;   // 관측된 가장 바깥 차선까지만 주행 가능 (보수적)
  for (double l = 0; l <= dl - lane_width / 2 + .05; l += lane_width) r.lanes.push_back(l);
  for (double l = -lane_width; l >= dr + lane_width / 2 - .05; l -= lane_width) r.lanes.push_back(l);
  return r;
}
}  // namespace

LocalRoad LocalRoad::build(const LaneFrame* last, const Pose2& P, double odo, double now, const Polyline& pts, const DriveConfig& c) {
  LocalRoad r;
  r.ok = last && now - last->stamp <= c.road_max_age && std::abs(odo - last->odo) <= c.road_max_m;
  if (r.ok) r.frame = road_from_lane(*last, P, c.lane_width);
  if (r.frame.center.size() > 1) {
    Projection pv = project(r.frame.center, {0, 0}); double bd = kInf;
    for (double l : r.frame.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); r.lane_d = l; }
    r.blocked = CorridorPlanner::lane_blocked(r.frame, pts, r.lane_d, c.blocked_ahead, c.blocked_half, &r.block_s);
  }
  return r;
}

// ---------------- CueFilter (Mission._filter_dets) ----------------
CueFilter::CueFilter(const MissionConfig& c) : c_(&c), deb_(c.confirm_frames, c.confirm_hold_s, c.confirm_window, c.class_confirm) {}
void CueFilter::update(double t, const std::vector<Detection>* in) {
  deb_.now = t;
  if (!in) return;
  const MissionConfig& c = *c_;
  std::set<std::string> present; dets_.clear();
  for (auto& d : *in) {
    if (d.cls == "slow_down" || d.cls == "no_speed_limit" || d.cls == "track_A" || d.cls == "track_B") continue;
    auto it = c.class_min_conf.find(d.cls);
    if (d.conf < (it == c.class_min_conf.end() ? c.min_conf : it->second)) continue;
    if (t - d.t > c.det_max_age_s) continue;
    if (has_cls(c.cone_cues, d.cls) && !(std::isfinite(d.x) && std::isfinite(d.y) && d.x > 0 && d.x <= c.cone_trigger_x && std::abs(d.y) <= c.cone_trigger_y)) continue;
    if (has_cls(c.ground_cues, d.cls)) {
      double lim = d.cls == "road_slow" ? c.slow_ground_trigger_x : has_cls(c.crosswalk_cues, d.cls) ? c.crosswalk_trigger_x : c.cue_trigger_x;
      if (!std::isfinite(d.x) || d.x <= 0 || d.x > lim) continue;
    }
    if (d.cls == "road_slow" && std::isfinite(d.y) && std::abs(d.y) > .35) continue;
    if (has_cls(c.crosswalk_cues, d.cls) && std::isfinite(d.y) && std::abs(d.y) > c.crosswalk_max_y) continue;
    present.insert(d.cls); dets_.push_back(d);
  }
  deb_.update(present, t);
}

// ---------------- CorridorPath (회피·라바콘 공통 경로 생성) ----------------
std::optional<Polyline> CorridorPath::step(const RoadFrame& road, const PlanContext& c, PathSource src, std::string* reason) {
  const Pose2& P = c.pose; rf = road;
  const ActivePath* prev = c.active && c.active->source == src && c.active->world.size() > 3 ? c.active : nullptr;
  if (rf.center.size() < 2) { ok = false; return std::nullopt; }
  Polyline pts = *c.pts; pts.insert(pts.end(), extra.begin(), extra.end());   // (R3.1h) 계획 제약: LiDAR + 섬 경계 기억 (계획은 섬 경계도 물체 여유로 보수적)   // 도로 모델 무효: 새 경로·기존 경로 재검증 불가 -> 경로 없음(정지)
  if (prev) {   // 기존 경로 우선 유지 판정
    const AvoidConfig& k = planner.cfg; Polyline lp = to_local(P, prev->world);
    const double ahead = path_ahead(*prev, P);
    std::string why; double mc = kInf;
    // 검증 거리: 남은 경로 - .45 m (추종 법칙 전방주시가 경로 끝을 넘지 않는 범위)
    const bool fine = lp.size() > 5 && planner.verify(rf, lp, *c.pts, c.k, std::max(c.speed, .2), std::max(.5, ahead - .45), &mc, &why, &extra);   // 검증: 섬 경계 = 경계선
    const bool edge_bad = !fine && why == "road_edge";
    bool end_bad = false;
    if (std::isfinite(rf.goal)) {   // (R3.1h) 목표 적합성: 경로 끝이 목표 영역 밖이면 재계획 (직전 계획이 도달 불가면 .20 m 주행마다만 재평가)
      Projection pe = project(rf.center, lp.back());
      end_bad = std::abs(pe.lateral - rf.goal) > std::max(.03, rf.lane_width / 2 - planner.fp.half - k.edge_margin) && !(goal_state == 3 && c.odo - goal_odo_ < .20);
    } else if (!rf.lanes.empty()) {   // 경로 끝 = 차로 중심 정렬
      Projection pe = project(rf.center, lp.back()); double b = kInf;
      for (double l : rf.lanes) b = std::min(b, std::abs(pe.lateral - l));
      end_bad = b > k.keep_end_tol;
    }
    if (c.new_lane) { edge_n_ = edge_bad ? edge_n_ + 1 : 0; end_n_ = end_bad ? end_n_ + 1 : 0; }
    const char* replan = nullptr;
    if (!fine && !edge_bad) replan = "replan_unsafe";                  // 충돌·추종 실패: 즉시
    else if (mc < k.keep_clear) replan = "replan_clearance";            // 근접 장애물: 즉시
    else if (ahead < k.keep_ahead) replan = "replan_ahead";
    else if (edge_n_ >= k.keep_noise_n) replan = "replan_road_edge";    // 경계 위반 연속 확인
    else if (end_n_ >= k.keep_noise_n) replan = "replan_end_align";
    if (!replan) {   // 경계 위반이 연속 확인 전이어도 충돌·추종 검증은 통과한 상태 (verify 는 충돌 검사 후 경계 검사)
      ok = true; last = "kept"; if (reason) *reason = "kept"; return std::nullopt;
    }
    last = replan;
  }
  std::vector<Vec2> prev_sd;   // 확정 경로를 현재 도로좌표 (s,d) 로 -> 경로 연속성 비용
  if (prev) {
    Projection pv = project(rf.center, {0, 0});
    for (auto& q : to_local(P, prev->world)) { Projection pr = project(rf.center, q); prev_sd.push_back({pr.station - pv.station, pr.lateral}); }
  }
  AvoidPlan ap = planner.plan(rf, pts, c.k, std::max(c.speed, .2), prev_sd);
  if (reason) *reason = ap.reason;
  goal_state = ap.goal_state; if (goal_state == 3) goal_odo_ = c.odo;
  if (ap.ok) { ok = true; if (!prev) last = "new"; return to_world(P, ap.path); }
  last = "fail";
  ok = prev && verify(c, to_local(P, prev->world));   // 기존 확정 경로를 최신 스캔으로 재검증 -> 유효하면 유지, 아니면 경로 없음 (정지)
  return std::nullopt;
}
bool CorridorPath::verify(const PlanContext& c, const Polyline& local) const {
  std::string why; double mc;
  return rf.center.size() > 1 && local.size() > 5 && planner.verify(rf, local, *c.pts, c.k, std::max(c.speed, .2), 1.0, &mc, &why, &extra);
}

// ---------------- DoneMission ----------------
MissionResult DoneMission::update(const PlanContext&, MissionBoard&, MissionPlan& p) {
  p.path = PathRequest::None; cap(p, 0, "done"); p.hold_brake = true; return {};
}

// ---------------- MissionManager ----------------
MissionManager::MissionManager(const DriveConfig& c)
    : c_(c), board_(c.mission), lane_(c), obstacle_(c), cones_(c), branch_(c), parking_(c), slow_(c), stop_(c) { apply_start_state(); }

void MissionManager::apply_start_state() {   // start_state 는 초기 모드만 정함 (출발 허가는 DriveCore start)
  const std::string& s = c_.mission.start_state;
  active_ = &lane_;
  if (s == "CONES") active_ = &cones_;
  else if (s == "PARKING" || s == "PARKING_MANEUVER") active_ = &parking_;
  else if (s == "DONE") active_ = &done_;
  if (s.rfind("SLOW", 0) == 0) slow_.start_slow();
  board_.active = active_->name();
}

void MissionManager::reset() {
  board_ = MissionBoard(c_.mission);
  for (PathMission* m : std::initializer_list<PathMission*>{&lane_, &obstacle_, &cones_, &branch_, &parking_, &done_}) m->reset();
  slow_.reset(); stop_.reset();
  apply_start_state();
}

bool lane_corridor_hit(const PlanContext& c, const Polyline& pts, const DriveConfig& cfg) {
  if (pts.empty() || !c.road || !c.road->ok || c.road->frame.center.size() < 2) return false;
  // 코너 원호 추종 중: 도로 모델(차로 중심)이 실제 경로와 불일치할 수 있음 (R3.1b 원칙) -> 차로 통로 판정 생략, 기본 경로 판정만
  //   (실차 234411 재생: 코너 출구 원호 중 487.83 s 프레임(방위 +23°, 다음 프레임 -25°)에서 가려진 오른쪽 상자를 모른 채 오른쪽 경로 승인)
  if (c.active && c.active->source == PathSource::Arc) return false;
  return CorridorPlanner::lane_blocked(c.road->frame, pts, c.road->lane_d, cfg.corridor_ahead, cfg.blocked_half);
}
void MissionManager::sense_obstacles(const PlanContext& c) {
  board_.obstacle_scene = false; board_.obstacle_matched = 0; board_.obstacle_blocking = false; board_.obstacle_pts.clear();
  if (!c.new_signs) return;
  const MissionConfig& m = c_.mission;
  board_.obstacle_scene = obstacle_scene(c.new_signs->dets, c.t, m.det_max_age_s);
  PoseSample ps;   // 검출(촬영 시각 차량좌표) -> 현재 차량좌표 (스캔 점과 같은 좌표)
  if (!c.pts || !c.hist || !c.hist->at(c.new_signs->stamp, ps) || !ps.valid) return;
  std::vector<Detection> ds;
  for (auto d : c.new_signs->dets) if (std::isfinite(d.x) && std::isfinite(d.y) && c.t - d.t <= m.det_max_age_s) {
    Vec2 q = c.pose.to_local(ps.pose.to_world({d.x, d.y})); d.x = q.x; d.y = q.y; ds.push_back(d); }
  ObstacleMatch om = obstacle_match(*c.pts, ds, m.obstacle_link, m.obstacle_match_conf);
  board_.obstacle_matched = om.matched;
  board_.obstacle_pts = om.points;
  // (R3.1d A안) 장애물 확인 = 막힘을 만든 군집이 카메라 obstacle 과 매칭될 때. 매칭 군집 점만으로 기존 막힘 판정 함수를 같은 기준으로 다시 적용
  //   (다른 위치의 매칭 군집 - 예: 옆을 지나는 상자 - 이 표지판 기둥 등 비매칭 막힘을 장애물로 확정하지 않음. 실차 run80_20261212_003813)
  // (R3.1h) 막힘 = 기본 경로(현재 확정 경로) 실제 추종 자세의 차체 영역 검사 (차로 중심 ±blocked_half·원호 경로 별도 판정 통합)
  // (R3.1j) + 차로 통로 막힘: 같은 매칭 군집 점이 자차 차로 중심 ±blocked_half, corridor_ahead(2.0 m) 안에 있음 (LocalRoad.blocked 와 같은 함수). 코너 원호 중 생략
  //   기본 경로 rollout 만으로 판정하면 곡선 탈출·방위 편차 중 기본 경로가 늦게 막혀 확인·진입이 늦어짐 (실차 234411: 카메라 검출 487.1 s,
  //   차로 통로 막힘 487.83 s(1.37 m), 기본 경로 막힘 488.22 s(0.92 m) -> 회피 공간 부족)
  if (om.matched > 0) {
    const bool base = board_.base_poses.size() > 1 && SafetySupervisor::free_distance(board_.base_poses, om.points, c_.fp, c_.avoid.margin, nullptr) < board_.base_len - 1e-6;
    board_.obstacle_blocking = base || lane_corridor_hit(c, om.points, c_);
  }
}
double path_poses(const Polyline& local, double k, double speed, double horizon, std::vector<Pose2>& out) {
  // (R3.1h) 경로의 실제 추종 법칙 rollout 자세 (CorridorPlanner::verify 와 같은 rollout, horizon 까지). 실패 시 빈 자세, 0
  out.clear(); Reference ref;
  if (local.size() < 2 || !ref.build(local)) return 0;
  const double dist = std::min(horizon, ref.end() - .05);
  if (dist < .10 || !rollout(ref, nullptr, Pose2{}, k, std::max(speed, .2), dist, SteerModel{}, out)) { out.clear(); return 0; }
  double len = 0; for (size_t i = 1; i < out.size(); ++i) len += std::hypot(out[i].x - out[i - 1].x, out[i].y - out[i - 1].y);
  return len;
}
void MissionManager::base_path(const PlanContext& c) {
  // (R3.1h) 기본 경로 = 현재 확정 경로 (blocked_ahead 까지)
  board_.base_poses.clear(); board_.base_len = 0;
  if (c.active && c.active->world.size() > 1) board_.base_len = path_poses(to_local(c.pose, c.active->world), c.k, c.speed, c_.blocked_ahead, board_.base_poses);
}
void MissionManager::switch_to(PathMission* m, const PlanContext& c, const std::string& why, bool call_enter) {
  board_.reason = why; active_ = m; board_.active = m->name();
  if (call_enter) m->enter(c, board_);
}

void MissionManager::perceive(const PlanContext& c, PlanTelemetry& tel) {
  board_.tel = &tel;
  lane_.perceive(c, board_); cones_.perceive(c, board_); branch_.perceive(c, board_);
}

PathMission* MissionManager::provider(PathRequest r) {
  switch (r) { case PathRequest::Lane: return &lane_; case PathRequest::Avoid: return &obstacle_; case PathRequest::Cones: return &cones_;
    case PathRequest::Branch: return &branch_; default: return nullptr; }
}

MissionPlan MissionManager::update(const PlanContext& c, PlanTelemetry& tel) {
  board_.tel = &tel;
  MissionPlan p;
  board_.cues.update(c.t, c.new_signs ? &c.new_signs->dets : nullptr);
  p.v_cap = c_.mission.v_cruise; p.cap_source = "cruise";
  // 1) 단서 기억 (비활성 미션 포함)
  board_.active = active_->name();
  base_path(c);
  sense_obstacles(c);
  branch_.observe(c, board_); obstacle_.observe(c, board_); parking_.observe(c, board_);
  // 2) 진입: 우선순위가 활성 미션 잠금 수준보다 높고 진입 조건 충족 (주차 > 라바콘 > 갈림길 > 장애물)
  if (active_ != &parking_ && active_ != &done_)
    for (PathMission* m : std::initializer_list<PathMission*>{&parking_, &cones_, &branch_, &obstacle_})
      if (m != active_ && m->priority() > active_->lock() && m->trigger(c, board_)) { switch_to(m, c, m->entry_reason()); break; }
  // 3) 계획 주석 + 활성 미션 갱신 (종료 시 기본 주행/완료로 전환)
  for (PathMission* m : std::initializer_list<PathMission*>{&lane_, &obstacle_, &cones_, &branch_, &parking_}) m->annotate(c, board_, p);
  const bool lane_tick = active_ == &lane_, plan_tick = active_ == &obstacle_;
  MissionResult r = active_->update(c, board_, p);
  if (r.next == MissionNext::Lane) switch_to(&lane_, c, r.why);
  else if (r.next == MissionNext::Done) { switch_to(&done_, c, r.why); done_.update(c, board_, p); }
  if (lane_tick) obstacle_.advise_idle(c, board_, p);
  if (lane_tick || plan_tick) branch_.advise_idle(c, board_, p);   // (R3.1h) 갈림길 접근 감속·정지는 공통 계획 중에도 (장애물·A/B·섬 동시 판단)
  // 4) 속도 미션 (서행 -> 정지선; 주차·완료 중 정지선 미션 정지)
  slow_.update(c, board_, p);
  if (active_ != &parking_ && active_ != &done_) stop_.update(c, board_, p);
  board_.stop_pending = stop_.mode() != "NONE";
  p.speed_mode = slow_.mode(); p.stop_mode = stop_.mode(); p.path_mode = active_->mode(); p.reason = board_.reason;
  return p;
}
}  // namespace tt02
