#include <algorithm>
#include "tt02_core/drive_core.hpp"
#include <chrono>

namespace tt02 {
DriveCore::DriveCore(const DriveConfig& c) : c_(c), missions_(c_) {
  sup_.cfg = c.safety; arbiter_.cfg = c.arbiter; pi0_ = pi_ = c.speed;
  speed_plan0_.creep = c.mission.v_creep; speed_plan0_.coast = c.mission.stop_coast_m; speed_plan0_.decel = c.mission.stop_profile_decel;
  speed_plan_ = speed_plan0_;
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

// 계획 주기: 입력 스냅샷 -> 공통 도로 모델 -> 미션 인식(항상) -> 미션 판단(허가 중) -> 담당 미션 경로 후보 -> PathArbiter -> 게시
PlanTelemetry DriveCore::plan_tick(double now) {
  auto t0 = std::chrono::steady_clock::now();
  PlanTelemetry tel; tel.t = now;
  bool armed, ever; uint64_t gen; { std::lock_guard<std::mutex> l(out_mu_); armed = armed_; ever = ever_armed_; gen = gen_; }
  if (gen != plan_seen_gen_) { plan_seen_gen_ = gen; if (armed) { missions_.reset(); last_path_ = PathRequest::None; } }   // 재출발: 미션 판단 상태 초기화
  Inputs in; { std::lock_guard<std::mutex> l(in_mu_); in = in_; }   // 스냅샷 (복사 후 잠금 해제)
  const MotionState& m = in.motion; const Pose2& P = m.pose;
  const bool new_lane = in.lane && in.lane->seq != in.lane_seq_used && in.lane->pose_ok;
  const bool new_signs = in.signs && in.signs->seq != in.sign_seq_used;
  if (new_lane || new_signs) { std::lock_guard<std::mutex> l(in_mu_); if (new_lane) in_.lane_seq_used = in.lane->seq; if (new_signs) in_.sign_seq_used = in.signs->seq; }
  if (new_lane) { last_lane_ = *in.lane; tel.lane_seq = in.lane->seq; tel.new_lane = true; }
  const ScanFrame* scan = in.scan && in.scan->pose_ok ? &*in.scan : nullptr;
  Polyline pts; if (scan) for (auto& q : scan->pts) pts.push_back(P.to_local(scan->pose.to_world(q)));
  LocalRoad road = LocalRoad::build(last_lane_ ? &*last_lane_ : nullptr, P, m.odo, now, pts, c_);
  tel.lane_blocked = road.blocked;
  PlanContext ctx; ctx.t = now; ctx.odo = m.odo; ctx.speed = m.speed; ctx.k = m.k_applied; ctx.pose = P;
  ctx.new_lane = new_lane ? &*last_lane_ : nullptr; ctx.last_lane = last_lane_ ? &*last_lane_ : nullptr; ctx.new_signs = new_signs ? &*in.signs : nullptr;
  ActivePath cur; { std::lock_guard<std::mutex> l(out_mu_); cur = active_; }
  ctx.scan = scan; ctx.pts = &pts; ctx.road = &road; ctx.hist = &hist_; ctx.last_path = last_path_; ctx.active = &cur;
  missions_.perceive(ctx, tel);
  MissionPlan plan;
  if (armed) plan = missions_.update(ctx, tel);
  else { plan.path = PathRequest::None; plan.v_cap = 0; plan.hold_brake = true; plan.cap_source = plan.path_mode = plan.reason = ever ? "STOPPED" : "WAIT"; }
  last_path_ = plan.path;
  // 경로: 담당 미션 후보 -> PathArbiter
  PathMission* prov = armed ? missions_.provider(plan.path) : nullptr;
  std::optional<ActivePath> cand; if (prov) cand = prov->propose(ctx, plan, tel);
  ArbiterResult ar = arbiter_.decide(ctx, plan, cur, cand, prov);
  ActivePath next = ar.next; bool path_ok = ar.ok;
  if (!armed) { next = ActivePath{}; path_ok = false; }
  else if (!path_ok) { next = ActivePath{}; plan.v_cap = 0; plan.cap_source = road.ok ? "path_lost" : "road_stale"; }
  if (prov) prov->finalize(ctx, next, plan);
  {   // 게시: 계산 중 stop/start 로 세대가 바뀌었으면 버림 (이전 세대 계획이 주행을 다시 허가하지 않음)
    std::lock_guard<std::mutex> l(out_mu_);
    if (gen_ == gen) { active_ = next; plan_ = plan; plan_stamp_ = now; plan_gen_ = gen; }
    else plan.info = "discarded_stale_generation";
  }
  tel.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  tel.path_mode = plan.path_mode; tel.speed_mode = plan.speed_mode; tel.stop_mode = plan.stop_mode; tel.reason = plan.reason; tel.info = plan.info;
  tel.cap_source = plan.cap_source; tel.v_cap = plan.v_cap; tel.source = to_string(next.source); tel.arbiter = armed ? ar.how : "none"; tel.path_ok = path_ok; tel.path_seq = next.seq;
  tel.stop_odo = plan.stop.active ? plan.stop.stop_odo : kNaN;
  if (path_ok && next.world.size() > 1) { tel.path = resample(to_local(P, next.world), .10); if (tel.path.size() > 40) tel.path.resize(40); }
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
