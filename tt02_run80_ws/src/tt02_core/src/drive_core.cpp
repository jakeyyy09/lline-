#include <algorithm>
#include "tt02_core/drive_core.hpp"
#include <chrono>

namespace tt02 {
namespace {
DriveConfig unify(DriveConfig c) {   // 차량 외곽 단일 출처: 미션 앞범퍼/후륜 기준도 fp 에서
  c.mission.front_x = c.fp.front; c.mission.rear_x = c.fp.rear; return c;
}
}  // namespace
DriveCore::DriveCore(const DriveConfig& c) : c_(unify(c)), missions_(c_) {
  sup_.cfg = c.safety; sup_.fp = c_.fp; arbiter_.cfg = c.arbiter; pi0_ = pi_ = c.speed;
  speed_plan0_.creep = c.mission.v_creep; speed_plan0_.coast = c.mission.stop_coast_m; speed_plan0_.decel = c.mission.stop_profile_decel;
  speed_plan_ = speed_plan0_;
  cam_obs_.cfg = c_.cam_obs; cam_obs_.fp = c_.fp; cam_obs_.link = c_.cone.link;
}

void DriveCore::on_motion(const MotionState& m) {
  bool reset = false;
  {
    std::lock_guard<std::mutex> l(in_mu_);
    const double last = in_.motion.stamp;
    if (!std::isfinite(m.stamp)) { ++st_.motion_stale; return; }
    if (std::isfinite(last) && !(m.stamp > last)) {
      // 역행·중복 stamp. 시계 초기화 = 노드 수신 시각(rx)도 직전 수신보다 크게 과거이고, 새 stamp 가 rx 와 일치 (새 시간축)
      // 그 외(rx 는 현재인데 stamp 만 과거) = 늦게 도착한 오래된 메시지 -> 버림 (이력·현재 자세 유지)
      reset = std::isfinite(m.rx) && std::isfinite(last_motion_rx_) && m.rx < last_motion_rx_ - c_.motion_late_max &&
              std::abs(m.rx - m.stamp) <= c_.motion_late_max;
      if (!reset) { ++st_.motion_stale; return; }
      ++st_.clock_reset; hist_.clear(); scan_pend_.reset();
      Inputs fresh; fresh.clock_epoch = in_.clock_epoch + 1; in_ = std::move(fresh);   // 이전 시간축 입력(스캔·차선·표지판) 전부 폐기
    }
    PoseSample s; s.t = m.stamp; s.odo = m.odo; s.pose = m.pose; s.k = m.k_applied; s.speed = m.speed; s.valid = m.ok;
    hist_.push(s);                                   // 순서 검사 통과한 자세만 이력에 넣음
    in_.motion = m; if (std::isfinite(m.rx)) last_motion_rx_ = m.rx;
    if (scan_pend_ && pend_expired(m.rx, m.stamp)) { scan_pend_.reset(); ++st_.scan_wait_timeout; }
    if (scan_pend_ && hist_.latest_t() >= scan_pend_->stamp) {   // 대기 중 스캔: 그 시각 자세가 도착하면 결합
      ScanFrame f = std::move(*scan_pend_); scan_pend_.reset();
      if (bind_scan(f)) { in_.scan = std::move(f); ++st_.scan_waited; } else ++st_.scan_no_pose;
    }
  }
  if (reset) stop("clock_reset");                   // 시간축 변경: 주행 허가 해제 (운용자 재start 필요)
}
bool DriveCore::pend_expired(double rx, double stamp) const {   // 자세 대기 상한: 수신 시각 기준 (없으면 stamp 기준)
  if (!scan_pend_) return false;
  if (std::isfinite(rx) && std::isfinite(scan_pend_->rx)) return rx - scan_pend_->rx > c_.scan_wait_max;
  return stamp - scan_pend_->stamp > c_.scan_wait_max;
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
  if (scan_pend_) { ++st_.scan_replaced; scan_pend_.reset(); }            // 더 새 스캔 도착: 대기 중이던 스캔 폐기 (사유 기록)
  if (hist_.latest_t() < f.stamp) { scan_pend_ = std::move(f); return; }   // 자세 미도착: 대기 (외삽 없음, 직전 정상 스캔 유지, 상한 scan_wait_max)
  if (bind_scan(f)) in_.scan = std::move(f);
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
  ++gen_; gen_pub_.store(gen_); armed_ = true; ever_armed_ = true;   // 새 세대: 이전 경로·계획 허가 폐기, 첫 계획 게시 전까지 중립
  active_ = ActivePath{}; plan_ = MissionPlan{}; plan_.hold_brake = true; plan_stamp_ = kNaN; stop_why_.clear();
  r.ok = true; return r;
}
void DriveCore::stop(const std::string& why) {
  {
    std::lock_guard<std::mutex> l(out_mu_);
    armed_ = false; ++gen_; gen_pub_.store(gen_); stop_why_ = why;
    active_ = ActivePath{}; plan_ = MissionPlan{}; plan_.hold_brake = true; plan_stamp_ = kNaN;
  }
  // 정지 래치 후 즉시 중립 게시. 이 잠금 이후 게시되는 제어·조향 주기는 새 세대를 보므로 이전 허가 명령이 나오지 않음
  std::lock_guard<std::mutex> l(cmd_mu_);
  if (sink_thr_) sink_thr_(1500);
  if (sink_steer_) sink_steer_(c_.steer_center_us);
}
void DriveCore::set_command_sinks(CmdSink steer, CmdSink throttle) {
  std::lock_guard<std::mutex> l(cmd_mu_); sink_steer_ = std::move(steer); sink_thr_ = std::move(throttle);
}
int DriveCore::publish_cmd(bool throttle, int us, uint64_t gen_snap) {
  if (pre_publish_hook_) pre_publish_hook_();
  std::lock_guard<std::mutex> l(cmd_mu_);
  if (gen_pub_.load() != gen_snap) us = throttle ? 1500 : c_.steer_center_us;   // 계산 중 stop/start: 이전 세대 명령 폐기, 중립
  const CmdSink& s = throttle ? sink_thr_ : sink_steer_;
  if (s) s(us);
  return us;
}
int DriveCore::steer_tick(double now, double* k_out, SteerTelemetry* tel) { uint64_t g = 0; int us = steer_compute(now, k_out, &g, tel); return publish_cmd(false, us, g); }
int DriveCore::control_tick(double now, ControlTelemetry* tel) {
  uint64_t g = 0; int us = control_compute(now, tel, &g); int out = publish_cmd(true, us, g);
  if (tel && out != us) { tel->throttle_us = out; tel->safety_reason = "generation_changed"; }
  return out;
}
void DriveCore::set_start_block(const std::string& reason) { std::lock_guard<std::mutex> l(out_mu_); block_ = reason; }
bool DriveCore::started() const { std::lock_guard<std::mutex> l(out_mu_); return armed_; }

// 계획 주기: 입력 스냅샷 -> 공통 도로 모델 -> 미션 인식(항상) -> 미션 판단(허가 중) -> 담당 미션 경로 후보 -> PathArbiter -> 게시
PlanTelemetry DriveCore::plan_tick(double now) {
  auto t0 = std::chrono::steady_clock::now();
  PlanTelemetry tel; tel.t = now;
  bool armed, ever; uint64_t gen; { std::lock_guard<std::mutex> l(out_mu_); armed = armed_; ever = ever_armed_; gen = gen_; }
  if (gen != plan_seen_gen_) { plan_seen_gen_ = gen; if (armed) { missions_.reset(); cam_obs_.reset(); cam_pend_.reset(); last_path_ = PathRequest::None; } }   // 재출발: 미션 판단 상태 초기화
  Inputs in; { std::lock_guard<std::mutex> l(in_mu_); in = in_; }   // 스냅샷 (복사 후 잠금 해제)
  if (in.clock_epoch != plan_epoch_) { plan_epoch_ = in.clock_epoch; last_lane_.reset(); missions_.reset(); cam_obs_.reset(); cam_pend_.reset(); last_path_ = PathRequest::None; }   // 시계 초기화: 이전 시간축 차선 폐기
  const MotionState& m = in.motion; const Pose2& P = m.pose;
  const bool new_lane = in.lane && in.lane->seq != in.lane_seq_used && in.lane->pose_ok;
  const bool new_signs = in.signs && in.signs->seq != in.sign_seq_used;
  if (new_lane || new_signs) { std::lock_guard<std::mutex> l(in_mu_); if (new_lane) in_.lane_seq_used = in.lane->seq; if (new_signs) in_.sign_seq_used = in.signs->seq; }
  if (new_lane) { last_lane_ = *in.lane; tel.lane_seq = in.lane->seq; tel.new_lane = true; }
  const ScanFrame* scan = in.scan && in.scan->pose_ok ? &*in.scan : nullptr;
  Polyline pts; if (scan) for (auto& q : scan->pts) pts.push_back(P.to_local(scan->pose.to_world(q)));
  // (R3.1c) 카메라 연속 검출 장애물 중 LiDAR 미관측분을 가상 점유로 추가 -> 막힘 판정·회피 계획 (안전 제어는 LiDAR만)
  if (new_signs) cam_pend_ = *in.signs;
  if (cam_pend_) {   // 촬영 시각 자세로 world 변환. 자세 미도착이면 다음 주기까지 대기 (외삽 없음), 0.5 s 넘으면 폐기
    PoseSample ps; bool ok; double latest; { std::lock_guard<std::mutex> l(in_mu_); ok = hist_.at(cam_pend_->stamp, ps) && ps.valid; latest = hist_.latest_t(); }
    if (ok) { cam_obs_.observe(cam_pend_->dets, ps.pose, cam_pend_->stamp); cam_pend_.reset(); }
    else if (latest >= cam_pend_->stamp || now - cam_pend_->stamp > .5) cam_pend_.reset();
  }
  LocalRoad road = LocalRoad::build(last_lane_ ? &*last_lane_ : nullptr, P, m.odo, now, pts, c_);
  // blk_pts: 막힘 판정용 (가상 점유 = 공칭 + 위치오차), obs_pts: 회피 계획용 (공칭 + 위치오차 일부, 나머지는 계획기 soft 여유)
  Polyline vblk, vplan;
  const int cam_n = cam_obs_.update(P, now, pts, &vblk, &vplan, road.frame.center.size() > 1 ? &road.frame : nullptr);
  Polyline blk_pts = pts, obs_pts = pts; blk_pts.insert(blk_pts.end(), vblk.begin(), vblk.end()); obs_pts.insert(obs_pts.end(), vplan.begin(), vplan.end());
  bool cam_blocked = false;   // 가상 점유만으로 자차 차로(또는 추종 원호) 막힘 -> 카메라 단독 확인 (LiDAR 미관측 장애물)
  if (cam_n > 0 && road.frame.center.size() > 1) {   // 가상 점유 포함 차로 막힘 재판정 (LocalRoad::build 와 같은 판정)
    road.blocked = CorridorPlanner::lane_blocked(road.frame, blk_pts, road.lane_d, c_.blocked_ahead, c_.blocked_half, &road.block_s);
    cam_blocked = CorridorPlanner::lane_blocked(road.frame, vblk, road.lane_d, c_.blocked_ahead, c_.blocked_half);
  }
  tel.lane_blocked = road.blocked;
  PlanContext ctx; ctx.t = now; ctx.odo = m.odo; ctx.speed = m.speed; ctx.k = m.k_applied; ctx.pose = P;
  ctx.new_lane = new_lane ? &*last_lane_ : nullptr; ctx.last_lane = last_lane_ ? &*last_lane_ : nullptr; ctx.new_signs = new_signs ? &*in.signs : nullptr;
  ActivePath cur; { std::lock_guard<std::mutex> l(out_mu_); cur = active_; }
  // (R3.1) 실제 추종 경로 기준 막힘: 코너 원호 추종 중에는 차선 모델 중심선(코너 출구 확폭부 등)이 실제 진행 경로와 달라
  // 원호 위 장애물을 차로 기준 판정이 놓칠 수 있음 (실차 run80_20261211_202026). 원호 추종 중에만 적용
  // (차선 경로는 같은 차선 프레임에서 생성되어 차로 기준 판정과 같은 대상 -> 적용하지 않음, 기존 직선 동작 유지)
  road.on_arc = cur.world.size() > 1 && cur.source == PathSource::Arc;
  if (road.on_arc) {
    road.path_blocked = CorridorPlanner::path_blocked(to_local(P, cur.world), blk_pts, c_.blocked_ahead, c_.blocked_half, &road.path_block_s);
    if (cam_n > 0) cam_blocked = cam_blocked || CorridorPlanner::path_blocked(to_local(P, cur.world), vblk, c_.blocked_ahead, c_.blocked_half);
  }
  tel.path_blocked = road.path_blocked; tel.block_s = road.block_s; tel.path_block_s = road.path_block_s;
  if (road.frame.center.size() > 1) {
    Projection pv = project(road.frame.center, {0, 0});
    tel.road_dl = road.frame.d_left; tel.road_dr = road.frame.d_right; tel.veh_d = pv.lateral; tel.veh_h = wrap(-pv.heading);
  }
  ctx.scan = scan; ctx.pts = &pts; ctx.obs_pts = &obs_pts; ctx.cam_obs_n = cam_n; ctx.cam_blocked = cam_blocked; ctx.road = &road; ctx.hist = &hist_; ctx.last_path = last_path_; ctx.active = &cur;
  missions_.perceive(ctx, tel);
  MissionPlan plan;
  if (armed) plan = missions_.update(ctx, tel);
  else { plan.path = PathRequest::None; plan.v_cap = 0; plan.hold_brake = true; plan.cap_source = plan.path_mode = plan.reason = ever ? "STOPPED" : "WAIT"; }
  last_path_ = plan.path;
  // 경로: 담당 미션 후보 -> PathArbiter
  PathMission* prov = armed ? missions_.provider(plan.path) : nullptr;
  std::optional<ActivePath> cand; if (prov) cand = prov->propose(ctx, plan, tel);
  ArbiterResult ar = arbiter_.decide(ctx, plan, cur, cand, prov);
  tel.arb_reject = ar.reject; tel.arb_dev = ar.dev;
  if (cam_n > 0) tel.avoid_reason += (tel.avoid_reason.empty() ? "cam=" : " cam=") + std::to_string(cam_n);   // (R3.1c) 기록용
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

int DriveCore::steer_compute(double now, double* k_out, uint64_t* gen_out, SteerTelemetry* tel) {
  (void)now;
  MotionState m; { std::lock_guard<std::mutex> l(in_mu_); m = in_.motion; }
  ActivePath a; MissionPlan p; bool armed; uint64_t g, pg;
  { std::lock_guard<std::mutex> l(out_mu_); a = active_; p = plan_; armed = armed_; g = gen_; pg = plan_gen_; }
  *gen_out = g;
  if (tel) { tel->gen = g; tel->path_seq = a.seq; tel->motion_stamp = m.stamp; }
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
  if (tel) tel->k_cmd = cmd;
  return us;
}

int DriveCore::control_compute(double now, ControlTelemetry* tel, uint64_t* gen_out) {
  MotionState m; std::optional<ScanFrame> scan; { std::lock_guard<std::mutex> l(in_mu_); m = in_.motion; scan = in_.scan; }
  ActivePath a; MissionPlan p; double pst; bool armed, ever; uint64_t g, pg;
  { std::lock_guard<std::mutex> l(out_mu_); a = active_; p = plan_; pst = plan_stamp_; armed = armed_; ever = ever_armed_; g = gen_; pg = plan_gen_; }
  *gen_out = g;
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
    tel->gen = g; tel->path_seq = a.seq; tel->scan_stamp = scan ? scan->stamp : kNaN; tel->motion_stamp = m.stamp;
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
