#include <algorithm>
#include "tt02_core/drive_core.hpp"
#include <chrono>

namespace tt02 {
const char* to_string(PathSource s) {
  switch (s) { case PathSource::Lane: return "lane"; case PathSource::Arc: return "arc"; case PathSource::Hold: return "hold";
    case PathSource::Avoid: return "avoid"; case PathSource::Cones: return "cones"; case PathSource::Branch: return "branch";
    case PathSource::Parking: return "parking"; default: return "none"; }
}

DriveCore::DriveCore(const DriveConfig& c) : c_(c), mission_(c.mission) {
  cones_.cfg = c.cone;
  sup_.cfg = c.safety; avoid_.cfg = c.avoid; pi0_ = pi_ = c.speed;
  speed_plan0_.creep = c.mission.v_creep; speed_plan0_.coast = c.mission.stop_coast_m; speed_plan0_.decel = c.mission.stop_profile_decel;
  speed_plan_ = speed_plan0_;
  corner_.width = c.lane_width;
}

void DriveCore::on_motion(const MotionState& m) {
  PoseSample s; s.t = m.stamp; s.odo = m.odo; s.pose = m.pose; s.k = m.k_applied; s.speed = m.speed; s.valid = m.ok; hist_.push(s);
  std::lock_guard<std::mutex> l(in_mu_);
  if (std::isfinite(in_.motion.stamp) && !(m.stamp >= in_.motion.stamp)) return;   // 역행 시각 무시
  in_.motion = m;
  if (scan_pend_ && hist_.latest_t() >= scan_pend_->stamp) {   // 대기 중 스캔: 그 시각 자세가 도착하면 결합
    ScanFrame f = std::move(*scan_pend_); scan_pend_.reset();
    if (bind_scan(f)) { in_.scan = std::move(f); ++st_.scan_waited; } else ++st_.scan_no_pose;
  }
}
bool DriveCore::bind_scan(ScanFrame& f) const {
  PoseSample ps; f.pose_ok = hist_.at(f.stamp, ps) && ps.valid;
  if (f.pose_ok) { f.pose = ps.pose; f.odo = ps.odo; }
  return f.pose_ok;
}
void DriveCore::on_scan(ScanFrame f) {
  std::lock_guard<std::mutex> l(in_mu_);
  double newest = in_.scan ? in_.scan->stamp : -kInf;
  if (scan_pend_) newest = std::max(newest, scan_pend_->stamp);
  if (!std::isfinite(f.stamp) || f.stamp <= newest) { ++st_.scan_stale; return; }
  if (hist_.latest_t() < f.stamp) { scan_pend_ = std::move(f); return; }   // 자세 미도착: 대기 (외삽 없음, 직전 정상 스캔 유지)
  if (bind_scan(f)) { in_.scan = std::move(f); scan_pend_.reset(); }
  else ++st_.scan_no_pose;                                                 // 이력 공백 등: 버리고 직전 정상 스캔 유지
}
void DriveCore::on_lane(const LaneFrame& f) {
  std::lock_guard<std::mutex> l(in_mu_);
  if (in_.lane && !(f.stamp > in_.lane->stamp)) { ++st_.lane_stale; return; }
  in_.lane = f;
}
void DriveCore::on_signs(const SignFrame& f) {
  std::lock_guard<std::mutex> l(in_mu_);
  if (in_.signs && !(f.stamp > in_.signs->stamp)) { ++st_.sign_stale; return; }
  in_.signs = f;
}
InputStats DriveCore::input_stats() const { std::lock_guard<std::mutex> l(in_mu_); return st_; }

std::string DriveCore::readiness(double now) const {   // 빈 문자열 = 출발 가능
  std::string r;
  {
    std::lock_guard<std::mutex> l(in_mu_);
    const MotionState& m = in_.motion;
    if (!m.ok || !std::isfinite(m.stamp) || now - m.stamp > c_.safety.max_pose_age) r = "motion_not_ready";
    else if (!in_.scan || now - in_.scan->stamp > c_.safety.max_scan_age || !sup_.scan_valid(*in_.scan)) r = "lidar_not_ready";
    else if (!in_.lane || !in_.lane->pose_ok || in_.lane->center.size() < 2 || now - in_.lane->stamp > c_.lane_max_age) r = "lane_not_ready";
    else if (!in_.signs || now - in_.signs->stamp > c_.start_sign_max_age) r = "yolo_sign_not_ready";
  }
  std::lock_guard<std::mutex> l(out_mu_);
  if (r.empty() && !block_.empty()) r = block_;
  return r;
}
StartResult DriveCore::start(double now) {
  StartResult r; r.reason = readiness(now);
  std::lock_guard<std::mutex> l(out_mu_);
  if (r.reason.empty() && armed_) r.reason = "already_started";
  if (!r.reason.empty()) return r;
  r.reason = ever_armed_ ? "restarted" : "started";
  ++gen_; armed_ = true; ever_armed_ = true;   // 새 세대: 이전 경로·계획 허가 폐기, 첫 계획 게시 전까지 중립
  active_ = ActivePath{}; plan_ = MissionPlan{}; plan_.hold_brake = true; plan_stamp_ = kNaN; stop_why_.clear();
  r.ok = true; return r;
}
void DriveCore::stop(const std::string& why) {
  std::lock_guard<std::mutex> l(out_mu_);
  armed_ = false; ++gen_; stop_why_ = why;
  active_ = ActivePath{}; plan_ = MissionPlan{}; plan_.hold_brake = true; plan_stamp_ = kNaN;
}
void DriveCore::set_start_block(const std::string& reason) { std::lock_guard<std::mutex> l(out_mu_); block_ = reason; }
bool DriveCore::started() const { std::lock_guard<std::mutex> l(out_mu_); return armed_; }

void DriveCore::reset_plan_state() {   // 재출발: 미션 상태·경로 유지 허가 초기화 (인식 추적기 corner_/cones_ 는 유지)
  mission_ = MissionSequencer(c_.mission);
  last_path_ = PathRequest::None; avoid_world_.clear(); avoid_ok_ = true; avoid_done_ = false;
  cone_prior_.reset(); cone_exit_ = false; cone_clear_odo_ = kNaN; branch_pair_n_ = 0;
  lane_good_world_.clear(); lane_good_t_ = -1e18; lane_arc_.reset();
}

// 인식 프레임 -> 현재 차량좌표 도로 모델 (LocalRoadModel: 최신 관측 우선, 장거리 world 지도 사용 안 함)
RoadFrame DriveCore::road_from_lane(const LaneFrame& f, const Pose2& now) const {
  RoadFrame r; r.lane_width = c_.lane_width;
  Polyline ctr = f.center;
  if (ctr.size() < 2) return r;
  // 중심선을 차량 뒤 0.4 m 까지 접선 연장
  Vec2 a = ctr[0], b = ctr[std::min<size_t>(3, ctr.size() - 1)]; Vec2 t = b - a; double L = norm(t);
  if (L > 1e-6) { t = t * (1 / L); Polyline ext; for (double u = .40 + a.x; u > .02; u -= .05) ext.push_back(a - t * u); ext.insert(ext.end(), ctr.begin(), ctr.end()); ctr = ext; }
  r.center = to_local(now, to_world(f.pose, ctr));
  // 관측 차선의 횡위치 (촬영 좌표에서 계산: 형상 동일)
  std::vector<double> offs;
  auto line_off = [&](const Polyline& ln) {
    std::vector<double> v; for (auto& p : ln) if (p.x > .45 && p.x < 1.3) { Projection q = project(f.center.size() > 1 ? ctr : f.center, p); v.push_back(q.lateral); }
    if (v.size() < 3) return kNaN;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  for (auto& o : f.observed) { double d = line_off(o.xy); if (std::isfinite(d)) offs.push_back(d); }
  if (f.has_left) { double d = line_off(f.left); if (std::isfinite(d)) offs.push_back(d); }
  if (f.has_right) { double d = line_off(f.right); if (std::isfinite(d)) offs.push_back(d); }
  double dl = c_.lane_width / 2, dr = -c_.lane_width / 2;
  for (double d : offs) { dl = std::max(dl, d); dr = std::min(dr, d); }
  r.d_left = dl; r.d_right = dr;   // 관측된 가장 바깥 차선까지만 주행 가능 (보수적)
  for (double l = 0; l <= dl - c_.lane_width / 2 + .05; l += c_.lane_width) r.lanes.push_back(l);
  for (double l = -c_.lane_width; l >= dr + c_.lane_width / 2 - .05; l -= c_.lane_width) r.lanes.push_back(l);
  return r;
}

PlanTelemetry DriveCore::plan_tick(double now) {
  auto t0 = std::chrono::steady_clock::now();
  PlanTelemetry tel; tel.t = now;
  bool armed, ever; uint64_t gen; { std::lock_guard<std::mutex> l(out_mu_); armed = armed_; ever = ever_armed_; gen = gen_; }
  if (gen != plan_seen_gen_) { plan_seen_gen_ = gen; if (armed) reset_plan_state(); }
  Inputs in; { std::lock_guard<std::mutex> l(in_mu_); in = in_; }   // 스냅샷 (복사 후 잠금 해제)
  const MotionState& m = in.motion; const Pose2& P = m.pose;
  // 1) 새 차선 프레임 -> 코너 추적 + 차선 기준경로 후보
  bool new_lane = in.lane && in.lane->seq != in_.lane_seq_used && in.lane->pose_ok;
  std::optional<Polyline> lane_cand; std::optional<ArcModel> arc_cand;
  if (new_lane) {
    { std::lock_guard<std::mutex> l(in_mu_); in_.lane_seq_used = in.lane->seq; }
    const LaneFrame& f = *in.lane; last_lane_ = f; tel.lane_seq = f.seq; tel.new_lane = true;
    CornerOutput co = corner_.update(f.has_left ? &f.left : nullptr, f.has_right ? &f.right : nullptr, f.center, f.pose, f.odo, f.stamp,
                                     f.left_yellow != 0, f.right_yellow != 0);
    tel.corner_status = co.status; tel.corner_dir = co.direction;
    if (co.use_arc && corner_.arc_allowed(P, m.odo, now)) { arc_cand = co.arc_world; lane_cand = co.arc_world.moved(P).sample(-.05, co.arc_world.radius * co.arc_world.angle + .6, .025); lane_cand = to_world(P, *lane_cand); }
    else if (co.reference_valid) lane_cand = to_world(f.pose, co.reference);
  }
  // 2) 도로 모델 + 최신 스캔 (현재 좌표). 도로 모델은 최근 차선 관측의 유효시간·유효거리 안에서만 (모든 미션 공통)
  const bool road_ok = last_lane_ && now - last_lane_->stamp <= c_.road_max_age && std::abs(m.odo - last_lane_->odo) <= c_.road_max_m;
  RoadFrame road; if (road_ok) road = road_from_lane(*last_lane_, P);
  Polyline pts; if (in.scan && in.scan->pose_ok) for (auto& q : in.scan->pts) pts.push_back(P.to_local(in.scan->pose.to_world(q)));
  double lane_d = 0; bool blocked = false;
  if (road.center.size() > 1) {
    Projection pv = project(road.center, {0, 0}); double bd = kInf;
    for (double l : road.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); lane_d = l; }
    blocked = CorridorPlanner::lane_blocked(road, pts, lane_d, c_.blocked_ahead, c_.blocked_half);
  }
  tel.lane_blocked = blocked;
  bool new_signs = in.signs && in.signs->seq != in_.sign_seq_used;
  if (new_signs) { std::lock_guard<std::mutex> l(in_mu_); in_.sign_seq_used = in.signs->seq; }
  // 2b) 라바콘: 카메라 cone 지면점(촬영 시각 자세로 world 고정) + 스캔 군집 추적 -> 통로 기하
  const ConeConfig& cc = c_.cone;
  if (new_signs) for (auto& d : in.signs->dets) {
    PoseSample ps;
    if (d.cls == "cone" && d.conf >= cc.auth_conf && std::isfinite(d.x) && std::isfinite(d.y) && hist_.at(in.signs->stamp, ps) && ps.valid)
      cone_auth_.push_back({in.signs->stamp, ps.pose.to_world({d.x, d.y})});
  }
  cone_auth_.erase(std::remove_if(cone_auth_.begin(), cone_auth_.end(), [&](auto& a) { return now - a.first > cc.auth_age; }), cone_auth_.end());
  if (in.scan && in.scan->pose_ok && in.scan->stamp != cone_scan_stamp_) {
    cone_scan_stamp_ = in.scan->stamp; std::vector<Vec2> aw; for (auto& a : cone_auth_) aw.push_back(a.second);
    cones_.update(cluster_scan(in.scan->pts, cc.link, 1), in.scan->pose, aw, P, c_.mission.rear_x);
  }
  bool in_cones = last_path_ == PathRequest::Cones;
  if (!in_cones) { cone_prior_.reset(); cone_exit_ = false; }
  std::optional<ConeGeometry> prior_l;
  if (cone_prior_) { const Pose2& w = cone_prior_->first; Vec2 q = P.to_local({w.x, w.y}); double h = wrap(w.yaw - P.yaw);
    prior_l = ConeGeometry{h, -q.x * std::sin(h) + q.y * std::cos(h), cone_prior_->second, false}; }
  Polyline cones_l = cones_.confirmed_local(P);
  std::optional<ConeGeometry> geo = cone_geometry(cones_l, in_cones, prior_l ? &*prior_l : nullptr);
  if (geo) { double nx = -std::sin(geo->heading), ny = std::cos(geo->heading); Vec2 w = P.to_world({geo->mid * nx, geo->mid * ny});
    cone_prior_ = std::make_pair(Pose2{w.x, w.y, wrap(P.yaw + geo->heading)}, geo->width); tel.cone_width = geo->width; }
  int ahead = 0; for (auto& q : cones_l) if (q.x > -.05 && q.x < 2.3) ++ahead;
  tel.cone_n = ahead; tel.cone_passed = cones_.passed();
  if (in_cones) {   // 완료: 진입 후 1개 이상 통과 + 전방 확정 콘 없음이 cone_clear_m 지속 + 차선 관측 있음
    if (cones_.passed() > cone_passed0_ && ahead == 0) { if (!std::isfinite(cone_clear_odo_)) cone_clear_odo_ = m.odo; }
    else cone_clear_odo_ = kNaN;
    cone_exit_ = std::isfinite(cone_clear_odo_) && m.odo - cone_clear_odo_ >= cc.clear_m && road.center.size() > 1;
  }
  // 2c) 갈림길 종료 판정: 진입 후 branch_min_m 이상 + 정상 차로쌍(간격 = 차로폭 ±0.08 m) 3프레임, 또는 branch_max_m 초과
  bool branch_exit = false;
  if (last_path_ == PathRequest::Branch) {
    if (new_lane) {
      const LaneFrame& f = *in.lane; bool pair = false;
      if (f.has_left && f.has_right) {
        auto med_y = [](const Polyline& l) { std::vector<double> v; for (auto& q : l) if (q.x > .45 && q.x < 1.1) v.push_back(q.y);
          if (v.size() < 3) return kNaN;
          std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; };
        double w = med_y(f.left) - med_y(f.right); pair = std::isfinite(w) && std::abs(w - c_.lane_width) <= .08;
      }
      branch_pair_n_ = pair ? branch_pair_n_ + 1 : 0;
    }
    double gone = m.odo - branch_odo0_;
    branch_exit = (gone >= c_.branch_min_m && branch_pair_n_ >= 3) || gone >= c_.branch_max_m;
  }
  // 3) 미션
  MissionInput mi; mi.t = now; mi.odo = m.odo; mi.speed = m.speed;
  if (new_signs) { mi.new_det_frame = true; mi.dets = in.signs->dets; }
  // 진입 후: 이번 적합 실패여도 직전 통로(world 고정)가 있고 전방 확정 콘이 남아 있으면 통로 유지 (마지막 한 쌍 구간)
  mi.cone_corridor = in_cones ? (geo.has_value() || (cone_prior_ && ahead > 0)) : (geo && !geo->single_row);
  mi.cone_path_ok = avoid_ok_; mi.cone_exit = cone_exit_;
  mi.branch_exit = branch_exit;
  { double fx = kInf; for (auto& q : pts) if (q.x > 0 && std::abs(q.y) <= avoid_.fp.half + .03) fx = std::min(fx, q.x);   // 주차: 차폭 띠 전방 최근접
    mi.front_obstacle_x = std::isfinite(fx) ? fx : kNaN; }
  if (new_lane) { mi.stop_line_x = in.lane->stop_line_x; mi.stop_line_odo = in.lane->odo; mi.new_fork_frame = true; mi.fork_x = in.lane->fork_x; }
  mi.lane_blocked = blocked; mi.avoid_path_ok = avoid_ok_; mi.avoid_done = avoid_done_;
  mi.branch_route_ok = last_lane_ && (last_lane_->has_left || last_lane_->has_right);
  MissionPlan plan;
  if (armed) plan = mission_.update(mi);
  else { plan.path = PathRequest::None; plan.v_cap = 0; plan.hold_brake = true; plan.cap_source = plan.path_mode = plan.reason = ever ? "STOPPED" : "WAIT"; }
  if (plan.path == PathRequest::Cones && last_path_ != PathRequest::Cones) {   // 라바콘 진입: 이전 회피 경로 폐기, 통과 수 기준점
    avoid_world_.clear(); avoid_ok_ = true; cone_passed0_ = cones_.passed(); cone_clear_odo_ = kNaN; }
  if (plan.path == PathRequest::Branch && last_path_ != PathRequest::Branch) { branch_odo0_ = m.odo; branch_pair_n_ = 0; }
  last_path_ = plan.path;
  avoid_done_ = false;
  // 4) 경로 생성 (요청별)
  ActivePath cur; { std::lock_guard<std::mutex> l(out_mu_); cur = active_; }
  std::optional<ActivePath> cand;
  auto make = [&](Polyline w, PathSource s, std::optional<ArcModel> arc = std::nullopt) { ActivePath a; a.world = std::move(w); a.source = s; a.arc = arc; a.stamp = now; a.odo = m.odo; return a; };
  if (plan.path == PathRequest::Lane) {
    if (lane_cand && usable_path(to_local(P, *lane_cand), .50, 6)) {
      cand = make(*lane_cand, arc_cand ? PathSource::Arc : PathSource::Lane, arc_cand);
      lane_good_world_ = *lane_cand; lane_good_t_ = now; lane_good_odo_ = m.odo; lane_arc_ = arc_cand;
    }
  } else if (plan.path == PathRequest::Avoid || plan.path == PathRequest::Cones) {
    std::vector<Vec2> prev_sd;
    if (avoid_world_.size() > 3 && road.center.size() > 1) {
      Projection pv = project(road.center, {0, 0});
      for (auto& q : to_local(P, avoid_world_)) { Projection pr = project(road.center, q); prev_sd.push_back({pr.station - pv.station, pr.lateral}); }
    }
    const RoadFrame* rf = &road; RoadFrame cone_road;
    if (!road_ok) tel.avoid_reason = "road_stale";
    if (plan.path == PathRequest::Cones && cone_prior_) {   // 라바콘: 두 콘 줄 = 주행 경계, 통로 중앙 = 기준선
      const Pose2& w = cone_prior_->first; Pose2 L{0, 0, 0}; Vec2 q = P.to_local({w.x, w.y}); L.x = q.x; L.y = q.y; L.yaw = wrap(w.yaw - P.yaw);
      for (double u = -.6; u <= 2.8; u += .05) cone_road.center.push_back(L.to_world({u, 0}));
      cone_road.lanes = {0.}; cone_road.lane_width = cone_prior_->second; cone_road.d_left = cone_prior_->second / 2; cone_road.d_right = -cone_prior_->second / 2;
      rf = &cone_road;
      prev_sd.clear();
      if (avoid_world_.size() > 3) { Projection pv = project(cone_road.center, {0, 0});
        for (auto& q2 : to_local(P, avoid_world_)) { Projection pr = project(cone_road.center, q2); prev_sd.push_back({pr.station - pv.station, pr.lateral}); } }
    }
    AvoidPlan ap; if (rf->center.size() > 1) { ap = avoid_.plan(*rf, pts, m.k_applied, std::max(m.speed, .2), prev_sd); tel.avoid_reason = ap.reason; }
    if (rf->center.size() < 2) avoid_ok_ = false;   // 도로 모델 무효: 새 경로·기존 경로 재검증 불가 -> 경로 없음(정지)
    else if (ap.ok) { avoid_world_ = to_world(P, ap.path); cand = make(avoid_world_, plan.path == PathRequest::Avoid ? PathSource::Avoid : PathSource::Cones); avoid_ok_ = true; }
    else {   // 기존 회피 경로를 최신 스캔으로 재검증 -> 유효하면 유지, 아니면 경로 없음 (정지)
      std::string why; double mc;
      avoid_ok_ = avoid_world_.size() > 5 && avoid_.verify(*rf, to_local(P, avoid_world_), pts, m.k_applied, std::max(m.speed, .2), 1.0, &mc, &why);
    }
    // 회피 종료: 자차 차로 전방 비어 있음 + 차로 중심/평행 정렬 (라바콘은 cone_exit 로 별도 판정)
    if (plan.path == PathRequest::Avoid && road.center.size() > 1) {
      Projection pv = project(road.center, {0, 0});
      bool free = !CorridorPlanner::lane_blocked(road, pts, lane_d, 1.4, c_.blocked_half);
      if (free && std::abs(pv.lateral - lane_d) < .05 && std::abs(wrap(-pv.heading)) < .05) { avoid_done_ = true; avoid_world_.clear(); }
    }
  } else if (plan.path == PathRequest::Branch && last_lane_) {
    const LaneFrame& f = *last_lane_;   // 선택 방향 경계선을 따라 차로 중앙 (경계선 기준 lane_width/2 안쪽)
    const Polyline* edge = plan.branch_side > 0 ? (f.has_left ? &f.left : nullptr) : (f.has_right ? &f.right : nullptr);
    if (edge && new_lane) { Polyline q = inner_reference(*edge, plan.branch_side, c_.lane_width / 2); if (usable_path(q, .5, 6)) cand = make(to_world(f.pose, q), PathSource::Branch); }
  }
  // 5) PathArbiter: 새 후보 승인 전 기존 유효 경로 유지
  ActivePath next = cur; bool path_ok = false;
  auto ahead_of = [&](const ActivePath& a) { if (a.world.size() < 2) return 0.; Polyline l = to_local(P, a.world); return length(l) - project(l, {0, 0}).station; };
  if (cand && ahead_of(*cand) >= .40) { next = *cand; next.seq = ++path_seq_; path_ok = true; }
  else if (plan.path == PathRequest::Lane && cur.world.size() > 1 && (cur.source == PathSource::Lane || cur.source == PathSource::Arc || cur.source == PathSource::Hold)) {
    bool arc_keep = cur.arc && corner_.arc_allowed(P, m.odo, now);
    bool hold_ok = now - lane_good_t_ <= c_.lane_hold_s && std::abs(m.odo - lane_good_odo_) <= c_.lane_hold_m && ahead_of(cur) >= .25;
    // 새 프레임이 없을 때는 기존 승인 경로 그대로 (라벨 유지). 새 프레임이 거부된 경우만 Hold
    if (arc_keep || hold_ok) { path_ok = true; if (!arc_keep && (new_lane || cur.source == PathSource::Hold)) { next.source = PathSource::Hold; next.arc.reset(); } else if (!arc_keep) next.arc.reset(); }
  } else if ((plan.path == PathRequest::Avoid || plan.path == PathRequest::Cones) && avoid_ok_ && cur.world.size() > 1) path_ok = true;
  else if (plan.path == PathRequest::Branch && cur.world.size() > 1 && ahead_of(cur) >= .25 && now - cur.stamp <= c_.lane_hold_s) path_ok = true;
  else if (plan.path == PathRequest::Parking || plan.path == PathRequest::None) path_ok = true;   // 개루프 조향 / 정지
  if (!armed) { next = ActivePath{}; path_ok = false; }
  else if (!path_ok) { next = ActivePath{}; plan.v_cap = 0; plan.cap_source = road_ok ? "path_lost" : "road_stale"; }
  if (last_lane_ && now - last_lane_->stamp > c_.lane_max_age && plan.path == PathRequest::Lane && !(next.arc && corner_.arc_allowed(P, m.odo, now))) {
    plan.v_cap = std::min(plan.v_cap, 0.); plan.cap_source = "lane_stale";
  }
  {   // 게시: 계산 중 stop/start 로 세대가 바뀌었으면 버림 (이전 세대 계획이 주행을 다시 허가하지 않음)
    std::lock_guard<std::mutex> l(out_mu_);
    if (gen_ == gen) { active_ = next; plan_ = plan; plan_stamp_ = now; plan_gen_ = gen; }
    else plan.info = "discarded_stale_generation";
  }
  tel.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  tel.path_mode = plan.path_mode; tel.speed_mode = plan.speed_mode; tel.stop_mode = plan.stop_mode; tel.reason = plan.reason; tel.info = plan.info;
  tel.cap_source = plan.cap_source; tel.v_cap = plan.v_cap; tel.source = to_string(next.source); tel.path_ok = path_ok; tel.path_seq = next.seq;
  tel.stop_odo = plan.stop.active ? plan.stop.stop_odo : kNaN;
  return tel;
}

int DriveCore::steer_tick(double now, double* k_out) {
  (void)now;
  MotionState m; { std::lock_guard<std::mutex> l(in_mu_); m = in_.motion; }
  ActivePath a; MissionPlan p; bool armed; uint64_t g, pg;
  { std::lock_guard<std::mutex> l(out_mu_); a = active_; p = plan_; armed = armed_; g = gen_; pg = plan_gen_; }
  if (g != steer_gen_) { steer_gen_ = g; last_k_cmd_ = 0; }   // 세대 변경: 이전 조향 명령 폐기
  if (!armed || pg != g) { k_state_ = 0; if (k_out) *k_out = 0; return c_.steer_center_us; }
  if (p.steer_override_us) { k_state_ = sm_.curvature(p.steer_override_us); return p.steer_override_us; }   // 주차 개루프 단계
  double cmd = last_k_cmd_;
  if (a.world.size() >= 2 || a.arc) {
    Reference ref; TrackCmd tc; ArcModel arc; const ArcModel* ap = nullptr;
    if (a.arc) { arc = a.arc->moved(m.pose); ap = &arc; }
    Polyline loc = to_local(m.pose, a.world);
    if ((ref.build(loc) || ap) && geometric_track(ref, std::max(m.speed, .05), Pose2{}, ap, tc)) cmd = tc.k;
  }
  last_k_cmd_ = cmd; int us = c_.steer_center_us;
  k_state_ = sm_.response(k_state_, cmd, 1. / kSteerRate, &us);
  if (k_out) *k_out = cmd;
  return us;
}

int DriveCore::control_tick(double now, ControlTelemetry* tel) {
  MotionState m; std::optional<ScanFrame> scan; { std::lock_guard<std::mutex> l(in_mu_); m = in_.motion; scan = in_.scan; }
  ActivePath a; MissionPlan p; double pst; bool armed, ever; uint64_t g, pg;
  { std::lock_guard<std::mutex> l(out_mu_); a = active_; p = plan_; pst = plan_stamp_; armed = armed_; ever = ever_armed_; g = gen_; pg = plan_gen_; }
  if (g != ctrl_gen_) { ctrl_gen_ = g; if (armed) { pi_ = pi0_; speed_plan_ = speed_plan0_; last_ctrl_t_ = kNaN; } }   // 재출발: 속도 계획·PI 초기화 (stop 은 PI 유지 -> 제동 펄스)
  double dt = std::isfinite(last_ctrl_t_) ? clip(now - last_ctrl_t_, 0., .1) : .02; last_ctrl_t_ = now;
  const bool parking = p.path == PathRequest::Parking;
  SafetyInput si; si.now = now; si.pose = m.pose; si.pose_stamp = m.stamp; si.pose_ok = m.ok; si.k = m.k_applied; si.speed = m.speed;
  si.scan = scan ? &*scan : nullptr; si.path_world = &a.world; si.arc_world = a.arc ? &*a.arc : nullptr; si.planner_stamp = pst; si.v_request = p.v_cap;
  si.open_loop_steer_us = parking ? p.steer_override_us : 0;   // 주차 개루프(전·후진): 고정 조향 rollout 으로 같은 안전검사
  SafetyResult sr = sup_.check(si);
  auto fill = [&](int us, double vt, bool brake, const char* src, double stop_rem) {
    if (!tel) return;
    tel->t = now; tel->v_target = vt; tel->v_allow = sr.v_allow; tel->speed = m.speed; tel->stop_rem = stop_rem; tel->scan_age = sr.scan_age;
    tel->pose_age = sr.pose_age; tel->s_free = sr.s_free; tel->throttle_us = us; tel->brake = brake; tel->speed_source = src; tel->safety_reason = sr.reason; tel->k_cmd = last_k_cmd_;
  };
  if (!armed) {   // 출발 전: 중립. stop 이후: 전진 중이면 제동 펄스 후 중립 (PI 제동 규칙)
    int us = 1500;
    if (ever) us = pi_.update(0, std::max(0., m.speed), dt, true); else pi_ = pi0_;
    fill(us, 0, ever, ever ? "stopped" : "wait_start", kNaN); return us;
  }
  if (pg != g) { pi_ = pi0_; fill(1500, 0, false, "wait_plan", kNaN); return 1500; }   // 새 세대 첫 계획 전
  double path_cap = 9;
  if (!parking && a.world.size() >= 5) { Reference ref; if (ref.build(to_local(m.pose, a.world))) path_cap = path_speed_cap(ref, m.k_applied, std::max(p.v_cap, .05), c_.path_lat_accel, c_.path_decel, c_.cap_delay, c_.k_rate_max); }
  if (a.arc) path_cap = std::min(p.v_cap, std::sqrt(c_.path_lat_accel * a.arc->radius) + .0);   // 원호: 횡가속 상한
  // 확정 경로 rollout 상 충돌거리(s_free)가 있으면 정지선과 같은 연속 감속 프로파일로 그 앞에 정지 (안전검사기 급정지 이전 단계)
  MissionPlan ps = p;
  if (!parking && !ps.stop.active && !ps.hold_brake && sr.sensors_ok && sr.path_ok && std::isfinite(sr.s_free)) {
    ps.stop.active = true; ps.stop.hold = false; ps.stop.source = "obstacle";
    ps.stop.stop_odo = m.odo + sr.s_free - std::max(0., c_.obstacle_stop_gap - c_.safety.margin);
    ps.stop.approach_cap = std::min(std::max(p.v_cap, 0.), c_.mission.stop_approach_v);
  }
  SpeedPlanOut so = speed_plan_.update(ps, m.odo, path_cap, sr.v_allow, sr.brake);   // 후진(주차)도 안전 허용속도·제동을 따름
  int us = pi_.update(so.target, std::max(0., m.speed), dt, so.brake);
  fill(us, so.target, so.brake, so.source, so.stop_rem);
  return us;
}
}  // namespace tt02
