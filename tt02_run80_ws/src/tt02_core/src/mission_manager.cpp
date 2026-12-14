// 공통 플랫폼 일부(LocalScene, CueFilter, TrajectoryCache) + MissionManager.
#include <cstring>
#include "tt02_core/fork.hpp"
#include "tt02_core/missions.hpp"

namespace tt02 {
const char* to_string(PathSource s) {
  switch (s) { case PathSource::Lane: return "lane"; case PathSource::Arc: return "arc"; case PathSource::Hold: return "hold";
    case PathSource::Avoid: return "avoid"; case PathSource::Cones: return "cones"; case PathSource::Branch: return "branch";
    case PathSource::Parking: return "parking"; default: return "none"; }
}

// ---------------- CueFilter ----------------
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

MissionResult DoneMission::update(const PlanContext&, MissionBoard&, MissionPlan& p) {
  p.path = PathRequest::None; cap(p, 0, "done"); p.hold_brake = true; return {};
}

// ---------------- MissionManager ----------------
MissionManager::MissionManager(const DriveConfig& c)
    : planner(c), c_(c), board_(c.mission), lane_(c), obstacle_(c, planner), cones_(c), branch_(c, planner), parking_(c), slow_(c), stop_(c) { apply_start_state(); }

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
  planner.reset();
  board_ = MissionBoard(c_.mission);
  for (PathMission* m : std::initializer_list<PathMission*>{&lane_, &obstacle_, &cones_, &branch_, &parking_, &done_}) m->reset();
  slow_.reset(); stop_.reset();
  apply_start_state();
}

bool lane_corridor_hit(const PlanContext& c, const Polyline& pts, const DriveConfig& cfg) {
  if (pts.empty() || !c.road || !c.road->ok || c.road->frame.center.size() < 2) return false;
  // (R4.0b) 코너 원호 추종 중에는 차로 통로 판정 생략 (R3.1j 방식). 원호 중 도로 모델 방위가 커서 통로 판정이 코너 밖 물체를
  //   조기에 잡아 정책 감속(blocked_no_plan)이 지속됨 (실차 030443). 실제 경로(기본 경로 rollout) 충돌 검사·안전 감속은 그대로
  if (c.active && c.active->source == PathSource::Arc) return false;
  return LatticeSearch::lane_blocked(c.road->frame, pts, c.road->lane_d, cfg.corridor_ahead, cfg.blocked_half);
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
  ObstacleMatch om = obstacle_match(c.road ? c.road->observed : *c.pts, ds, m.obstacle_link, m.obstacle_match_conf);
  board_.obstacle_matched = om.matched;
  board_.obstacle_pts = om.points;
  // (R3.1d A안) 장애물 확인 = 막힘을 만든 군집이 카메라 obstacle 과 매칭될 때. 매칭 군집 점만으로 기존 막힘 판정 함수를 같은 기준으로 다시 적용
  //   (다른 위치의 매칭 군집 - 예: 옆을 지나는 상자 - 이 표지판 기둥 등 비매칭 막힘을 장애물로 확정하지 않음. 실차 run80_20261212_003813)
  // (R3.1h) 막힘 = 기본 경로(현재 확정 경로) 실제 추종 자세의 차체 영역 검사 (차로 중심 ±blocked_half·원호 경로 별도 판정 통합)
  // (R3.1j) + 차로 통로 막힘: 같은 매칭 군집 점이 자차 차로 중심 ±blocked_half, corridor_ahead(2.0 m) 안에 있음 (LocalScene.blocked 와 같은 함수). 코너 원호 중 생략
  //   기본 경로 rollout 만으로 판정하면 곡선 탈출·방위 편차 중 기본 경로가 늦게 막혀 확인·진입이 늦어짐 (실차 234411: 카메라 검출 487.1 s,
  //   차로 통로 막힘 487.83 s(1.37 m), 기본 경로 막힘 488.22 s(0.92 m) -> 회피 공간 부족)
  if (om.matched > 0) {
    const bool base = board_.base_poses.size() > 1 && SafetySupervisor::free_distance(board_.base_poses, om.points, c_.fp, c_.avoid.margin, nullptr) < board_.base_len - 1e-6;
    board_.obstacle_blocking = base || lane_corridor_hit(c, om.points, c_);
  }
}
double path_poses(const Polyline& local, double k, double speed, double horizon, std::vector<Pose2>& out, const ArcModel* arc, bool lattice) {
  // (R3.1h) 경로의 실제 추종 법칙 rollout 자세 (LatticeSearch::verify 와 같은 rollout, horizon 까지). 실패 시 빈 자세, 0
  out.clear(); Reference ref; ref.lattice = lattice;
  if (local.size() < 2 || !ref.build(local)) return 0;
  const double dist = arc ? horizon : std::min(horizon, ref.end() - project(local,{0,0}).station - .12);
  if (dist < .10 || !rollout(ref, arc, Pose2{}, k, std::max(speed, .2), dist, SteerModel{}, out)) { out.clear(); return 0; }
  double len = 0; for (size_t i = 1; i < out.size(); ++i) len += std::hypot(out[i].x - out[i - 1].x, out[i].y - out[i - 1].y);
  return len;
}
void MissionManager::base_path(const PlanContext& c) {
  // (R3.1h) 기본 경로 = 현재 확정 경로 (blocked_ahead 까지)
  board_.base_poses.clear(); board_.base_len = 0;
  if (!c.active || c.active->world.size()<2) return;
  std::optional<ArcModel> arc;
  if (c.active->arc) arc=c.active->arc->moved(c.pose);
  board_.base_len=path_poses(to_local(c.pose,c.active->world), c.k, c.speed, c_.blocked_ahead,
                             board_.base_poses, arc ? &*arc : nullptr, c.active->lattice);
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
