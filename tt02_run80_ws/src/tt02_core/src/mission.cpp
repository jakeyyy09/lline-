#include "tt02_core/mission.hpp"
#include <algorithm>
#include <sstream>

namespace tt02 {
namespace {
bool has(const std::vector<std::string>& v, const std::string& s) { return std::find(v.begin(), v.end(), s) != v.end(); }
std::vector<std::string> cat(std::vector<std::string> a, const std::vector<std::string>& b) { a.insert(a.end(), b.begin(), b.end()); return a; }
std::string det_str(const std::vector<Detection>& ds, const std::vector<std::string>& cls) {
  const Detection* best = nullptr;
  for (auto& d : ds) if (has(cls, d.cls) && (!best || d.conf > best->conf)) best = &d;
  if (!best) return {};
  char b[96]; std::snprintf(b, sizeof b, std::isfinite(best->x) ? "%s:%.2f@%.2f" : "%s:%.2f", best->cls.c_str(), best->conf, best->x); return b;
}
}  // namespace

const char* to_string(PathRequest r) {
  switch (r) { case PathRequest::Lane: return "lane"; case PathRequest::Avoid: return "avoid"; case PathRequest::Cones: return "cones";
    case PathRequest::Branch: return "branch"; case PathRequest::Parking: return "parking"; default: return "none"; }
}

double stop_profile(double rem, double cap, double creep, double coast, double decel) {   // r78_stop
  if (!std::isfinite(rem) || !std::isfinite(cap) || cap < 0 || creep < 0 || coast < 0 || decel <= 0) return 0;
  if (rem <= coast) return 0;
  return std::min(cap, std::max(creep, std::sqrt(2 * decel * (rem - coast))));
}

double StopTracker::update(double x, double odo) {   // r78_stop_update
  if (!std::isfinite(odo)) return kNaN;
  if (std::isfinite(x)) {
    if (!locked()) { if (x >= min_first) { line_x = x; line_odo = odo; } }
    else {
      double p = line_x - (odo - line_odo);
      if (p - gate <= x && x <= p + fwd) {
        // Run80: 같은 선의 연속 관측은 odo 좌표에서 지수평균 (Run78A 는 최신값 대체 -> 관측 잡음이 그대로 정지 오차)
        double w = smooth > 0 ? (1 - smooth) * (line_odo + line_x) + smooth * (odo + x) : odo + x;
        line_x = w - odo; line_odo = odo; cand_w = kNaN; cand_n = 0;
      }
      else if (relock > 0 && p - relock <= x && x < p - gate) {
        double w = odo + x;
        if (std::isfinite(cand_w) && std::abs(w - cand_w) <= tol) { ++cand_n; cand_w = .5 * (cand_w + w); } else { cand_w = w; cand_n = 1; }
        if (cand_n >= confirm) { line_x = x; line_odo = odo; cand_w = kNaN; cand_n = 0; }
      }
    }
  }
  return locked() ? line_x - (odo - line_odo) - front - margin : kNaN;
}

MissionSequencer::MissionSequencer(const MissionConfig& c) : c_(c), deb_(c.confirm_frames, c.confirm_hold_s, c.confirm_window, c.class_confirm) {
  stop_trk_.front = c.stop_ref_x; stop_trk_.margin = c.stop_margin; stop_trk_.gate = c.stop_line_gate_m; stop_trk_.min_first = c.stop_line_min_first_x;
  stop_trk_.fwd = c.stop_line_fwd_m; stop_trk_.relock = c.stop_line_relock_m; stop_trk_.tol = c.stop_line_relock_tol; stop_trk_.confirm = c.stop_line_relock_n; stop_trk_.smooth = c.stop_line_smooth;
  stop_trk_.reset();
  slow_exit_.front = c.front_x; slow_exit_.margin = 0; slow_exit_.gate = .08; slow_exit_.min_first = .48; slow_exit_.fwd = .04; slow_exit_.reset();
  const std::string& s = c.start_state;
  started_ = s != "WAIT_START";
  if (s == "BRANCH") { path_mode_ = "BRANCH"; choice_ = c.branch_default; }
  else if (s == "CONES") { path_mode_ = "CONES"; phase_ = "search"; }
  else if (s == "PARKING" || s == "PARKING_MANEUVER") path_mode_ = "PARKING";
  else if (s == "DONE") path_mode_ = "DONE";
  if (s.rfind("SLOW", 0) == 0) { speed_mode_ = "SLOW"; slow_t0_ = 0; slow_mark_station_ = -1e9; }
}

bool MissionSequencer::start() { if (started_) return false; started_ = true; return true; }
void MissionSequencer::force_done(const std::string& why) { started_ = true; path_mode_ = "DONE"; why_ = why; }

void MissionSequencer::filter(const MissionInput& in) {   // Mission._filter_dets
  std::set<std::string> present; dets_.clear();
  for (auto& d : in.dets) {
    if (d.cls == "slow_down" || d.cls == "no_speed_limit" || d.cls == "track_A" || d.cls == "track_B") continue;
    auto it = c_.class_min_conf.find(d.cls);
    if (d.conf < (it == c_.class_min_conf.end() ? c_.min_conf : it->second)) continue;
    if (in.t - d.t > c_.det_max_age_s) continue;
    if (has(c_.cone_cues, d.cls) && !(std::isfinite(d.x) && std::isfinite(d.y) && d.x > 0 && d.x <= c_.cone_trigger_x && std::abs(d.y) <= c_.cone_trigger_y)) continue;
    if (has(c_.ground_cues, d.cls)) {
      double lim = d.cls == "road_slow" ? c_.slow_ground_trigger_x : has(c_.crosswalk_cues, d.cls) ? c_.crosswalk_trigger_x : c_.cue_trigger_x;
      if (!std::isfinite(d.x) || d.x <= 0 || d.x > lim) continue;
    }
    if (d.cls == "road_slow" && std::isfinite(d.y) && std::abs(d.y) > .35) continue;
    if (has(c_.crosswalk_cues, d.cls) && std::isfinite(d.y) && std::abs(d.y) > c_.crosswalk_max_y) continue;
    present.insert(d.cls); dets_.push_back(d);
  }
  deb_.update(present, in.t);
}

// ---------------- 정지선 (StopManager) ----------------
void MissionSequencer::stop_update(const MissionInput& in, MissionPlan& p) {
  const double t = in.t, odo = in.odo;
  if (stop_mode_ != "NONE" && deb_.confirmed(c_.light_cues)) { light_seen_ = true; stop_trk_.margin = c_.stop_margin; }
  auto set = [&](const char* m, const std::string& why) { stop_mode_ = m; reason_ = why; };
  if (stop_mode_ == "NONE") {
    if (odo < stop_cool_) return;
    bool light = deb_.confirmed(c_.stop_light_cues), cross = deb_.confirmed(c_.crosswalk_cues);
    if (light || cross) {
      stop_trk_.reset();
      stop_trk_.margin = (light || c_.crosswalk_margin < 0) ? c_.stop_margin : c_.crosswalk_margin;
      arm_odo_ = odo; light_seen_ = light;
      set("ARMED", std::string(light ? "light " : "crosswalk ") + det_str(dets_, light ? c_.stop_light_cues : c_.crosswalk_cues));
    }
  }
  // 촬영 시각(odo_frame) 기준 관측만 반영. 같은 관측을 현재 odo 와 짝지어 재사용하지 않음 (Run78A 샘플-홀드 결함 제거)
  if ((stop_mode_ == "ARMED" || stop_mode_ == "STOPPING") && std::isfinite(in.stop_line_x) && std::isfinite(in.stop_line_odo))
    stop_trk_.update(in.stop_line_x, in.stop_line_odo);
  if (stop_mode_ == "ARMED") {
    if (stop_trk_.locked()) { char b[64]; std::snprintf(b, sizeof b, "stop_line x=%.2f", stop_trk_.line_x); set("STOPPING", b); }
    else if (odo - arm_odo_ > c_.stop_arm_max_m) { set("NONE", "no_stop_line"); return; }
    else { cap(p, c_.stop_approach_v, "stop_armed"); return; }
  }
  if (stop_mode_ == "STOPPING") {
    double stop_odo = stop_trk_.station() - stop_trk_.front - stop_trk_.margin;  // 후륜축 odo 정지 목표
    p.stop = {true, stop_odo, std::max(c_.stop_approach_v, c_.v_creep), false, "stop_line"};
    double rem = stop_odo - odo;
    // 정지 판정: 정지선 근처(잔여 <= coast + 관측 전진허용 fwd)에서 실제로 멈춤. 속도계획기 래치와 같은 기준 사용
    if (rem <= c_.stop_coast_m) p.stop.hold = true;
    if (rem <= c_.stop_coast_m + c_.stop_line_fwd_m) {
      if (in.speed <= c_.stopped_speed) {
        if (!std::isfinite(stopped_t_)) stopped_t_ = t;
        if (t - stopped_t_ >= c_.stopped_hold_s) { t_stop_ = t; set("CHECK", "stopped"); }
      } else stopped_t_ = kNaN;
    } else stopped_t_ = kNaN;
    if (stop_mode_ == "STOPPING") return;
  }
  auto depart = [&](const char* why) {
    set("NONE", why); stop_cool_ = odo + c_.stop_cooldown_m; stop_trk_.reset(); stopped_t_ = kNaN; light_seen_ = false;
    deb_.drop(cat(c_.crosswalk_cues, c_.light_cues));
  };
  auto hold = [&] { p.stop = {true, odo, 0, true, "stop_wait"}; p.hold_brake = true; cap(p, 0, "stop_wait"); };
  if (stop_mode_ == "CHECK") {
    if (light_seen_) set("WAIT_LIGHT", "light_seen");
    else if (t - t_stop_ >= c_.light_check_s) set("WAIT_CROSS", "no_light");
    else { hold(); return; }
  }
  if (stop_mode_ == "WAIT_LIGHT") { if (deb_.confirmed(c_.green_cues)) { depart("green_light"); return; } hold(); return; }
  if (stop_mode_ == "WAIT_CROSS") { if (t - t_stop_ >= c_.crosswalk_wait_s) { depart("crosswalk_wait_done"); return; } hold(); return; }
}

// ---------------- 서행 (SpeedManager.update_zone + ConfirmedExitLine) ----------------
void MissionSequencer::slow_update(const MissionInput& in, MissionPlan& p) {
  const double odo = in.odo, limit = c_.v_cruise * c_.slow_ratio;
  if (speed_mode_ == "NORMAL") {
    std::vector<Detection> marks;
    for (auto& d : dets_) if (d.cls == "road_slow" && std::isfinite(d.x) && d.x > 0 && d.x <= c_.slow_ground_trigger_x && in.t - d.t >= 0 && in.t - d.t <= c_.det_max_age_s) marks.push_back(d);
    if (odo < slow_cool_ || marks.empty() || !deb_.confirmed({"road_slow"})) return;
    speed_mode_ = "SLOW"; reason_ = "road_slow " + det_str(marks, {"road_slow"}); slow_t0_ = in.t;
    slow_exit_.reset(); slow_pending_n_ = 0; slow_pending_w_ = kNaN;
    double mx = 1e9; for (auto& d : marks) mx = std::min(mx, d.x);
    slow_mark_station_ = odo + mx; deb_.drop({"road_slow"});
  }
  if (speed_mode_ != "SLOW") return;
  if (!c_.slow_line_release) { cap(p, limit, "slow_zone"); return; }
  bool stop_pending = stop_mode_ != "NONE" || deb_.confirmed(c_.crosswalk_cues) || deb_.confirmed(c_.stop_light_cues);
  double line = in.stop_line_x, lodo = in.stop_line_odo;
  if (std::isfinite(line) && (!std::isfinite(lodo) || lodo + line < slow_mark_station_ + .15)) line = kNaN;
  if (stop_pending && !slow_exit_.locked()) line = kNaN;
  if (std::isfinite(line) && slow_exit_.locked() && std::abs(lodo + line - slow_exit_.station()) > .10) line = kNaN;
  // update_confirmed
  double rem = kNaN; bool done = false;
  if (std::isfinite(line) && line >= .30) {
    double w = lodo + line, old = slow_exit_.station();
    if (std::isfinite(old) && std::abs(w - old) <= .08) { slow_pending_n_ = 0; slow_pending_w_ = kNaN; slow_exit_.update(line, lodo); rem = slow_exit_.pred(odo) - slow_exit_.front; done = true; }
    else if (line >= slow_exit_.min_first && (!std::isfinite(old) || w > old + .12)) {
      if (std::isfinite(slow_pending_w_) && 0 < in.t - slow_pending_t_ && in.t - slow_pending_t_ <= .65 && std::abs(w - slow_pending_w_) <= .09) { ++slow_pending_n_; slow_pending_w_ = .5 * (w + slow_pending_w_); }
      else { slow_pending_n_ = 1; slow_pending_w_ = w; }
      slow_pending_t_ = in.t;
      if (slow_pending_n_ >= 3) { slow_exit_.line_x = slow_pending_w_ - lodo; slow_exit_.line_odo = lodo; slow_pending_w_ = kNaN; slow_pending_n_ = 0; }
    }
  }
  if (!done) {
    if (slow_pending_n_ && in.t - slow_pending_t_ <= .65) rem = kNaN;
    else { if (slow_pending_n_) { slow_pending_n_ = 0; slow_pending_w_ = kNaN; } rem = slow_exit_.locked() ? slow_exit_.pred(odo) - slow_exit_.front : kNaN; }
  }
  if (std::isfinite(rem) && rem <= 0 && in.t - slow_t0_ >= c_.slow_ramp_s) {
    speed_mode_ = "NORMAL"; reason_ = "zone_end_line_passed"; slow_cool_ = odo + c_.slow_cooldown_m; slow_exit_.reset();
  }
  if (speed_mode_ == "SLOW") cap(p, limit, "slow_zone");
}

void MissionSequencer::set_path(const std::string& m, const std::string& why, const MissionInput& in) {
  path_mode_ = m; why_ = why; reason_ = why; odo0_ = in.odo; t_stuck_ = kNaN;
  if (m == "BRANCH") phase_ = why == "fork_seen" ? "committed" : "armed";
  else if (m == "CONES") phase_ = "avoid";
  else if (m == "PARKING") { step_ = 0; step_odo0_ = in.odo; step_pause_t_ = kNaN; }
  else phase_ = "armed";
}

// ---------------- 경로 미션 (PathManager) ----------------
void MissionSequencer::path_update(const MissionInput& in, MissionPlan& p) {
  const double t = in.t, odo = in.odo;
  std::string sa = deb_.which(c_.sign_a), sb = deb_.which(c_.sign_b);
  std::string sign = (!sa.empty() && !sb.empty()) ? "" : (!sa.empty() ? sa : sb);   // A/B 충돌 시 새 선택 금지
  if (!sign.empty() && odo >= fork_cool_ && !(path_mode_ == "BRANCH" && (phase_ == "committed" || phase_ == "exit"))) {
    char nw = has(c_.sign_a, sign) ? 'A' : 'B';
    if (nw != choice_ || choice_why_.empty()) { choice_ = nw; choice_why_ = det_str(dets_, {sign}); if (choice_why_.empty()) choice_why_ = sign; fork_cnt_ = 0; }
  }
  bool has_choice = choice_ && !choice_why_.empty();
  bool armed_mode = odo >= fork_cool_ && (path_mode_ == "LANE" || path_mode_ == "BRANCH");
  if (!armed_mode || in.lane_blocked) fork_cnt_ = 0;
  else if (in.new_fork_frame) fork_cnt_ = std::isfinite(in.fork_x) ? fork_cnt_ + 1 : 0;
  bool fork_ok = armed_mode && std::isfinite(in.fork_x) && fork_cnt_ >= c_.fork_confirm;
  // 표지판 누락 대응: V 가 확정되면 기본 방향 사용 (기록에 default_no_sign 표시)
  if (fork_ok && !has_choice && c_.branch_fallback_default) { choice_ = c_.branch_default; choice_why_ = "default_no_sign"; has_choice = true; }
  bool fork_ready = fork_ok && has_choice && in.branch_route_ok;
  // 장애물 확인 (YOLO obstacle + LiDAR 막힘)
  bool obs_seen = false;
  for (auto& d : in.dets) if (has(c_.obstacle_cues, d.cls) && d.conf >= c_.obstacle_min_conf && t - d.t <= c_.det_max_age_s) obs_seen = true;
  if ((obs_seen || in.obstacle_match) && t >= obs_block_t_) { obs_odo_ = odo; obs_t_ = t; }
  bool obs_ok = t >= obs_block_t_ && std::isfinite(obs_odo_) && odo - obs_odo_ <= c_.obstacle_mem_m && t - obs_t_ <= c_.obstacle_mem_s;
  bool cone_yolo = deb_.confirmed(c_.cone_cues) && odo >= cone_block_;
  bool park = deb_.confirmed(c_.parking_cues);
  if (park) { park = false; for (auto& d : dets_) if (has(c_.parking_cues, d.cls) && std::isfinite(d.x) && d.x <= c_.parking_trigger_x && d.conf >= c_.min_conf) park = true; }

  bool idle = path_mode_ == "LANE" || (path_mode_ == "BRANCH" && (phase_ == "armed" || phase_ == "approach"));
  if (path_mode_ != "PARKING" && path_mode_ != "DONE") {
    if (park && path_mode_ != "OBSTACLE" && !(path_mode_ == "BRANCH" && (phase_ == "committed" || phase_ == "exit"))) set_path("PARKING", "parking_sign", in);
    else if (idle && cone_yolo && in.cone_corridor && !(in.lane_blocked && obs_ok && !in.cone_corridor)) set_path("CONES", "cone_yolo_lidar", in);
    else if (idle && fork_ready && !in.lane_blocked) set_path("BRANCH", "fork_seen", in);
    else if (idle && in.lane_blocked && obs_ok && !in.cone_corridor) set_path("OBSTACLE", "lidar_block+yolo", in);
  }
  p.branch_side = choice_ ? (((choice_ == 'A') == c_.branch_a_left) ? 1 : -1) : 0;
  p.fork_enable = has_choice && odo >= fork_cool_ && (path_mode_ == "LANE" || (path_mode_ == "BRANCH" && phase_ != "exit"));
  const std::string& m = path_mode_;
  if (m == "LANE") {
    p.path = PathRequest::Lane;
    if (in.lane_blocked && !obs_ok) cap(p, c_.v_block, "lane_blocked_unconfirmed");  // 확인 전 감속
  } else if (m == "OBSTACLE") {
    p.path = PathRequest::Avoid; cap(p, c_.v_obstacle, "obstacle");
    if (!in.avoid_path_ok) { cap(p, 0, "avoid_no_path"); if (!std::isfinite(t_stuck_)) t_stuck_ = t; p.info = "no safe avoid path: stop and replan"; }
    else t_stuck_ = kNaN;
    if (in.avoid_done) { set_path("LANE", "avoid_done", in); obs_odo_ = kNaN; obs_t_ = -1e18; obs_block_t_ = t + c_.obstacle_retry_s; p.path = PathRequest::Lane; }
  } else if (m == "BRANCH") {
    if (phase_ == "armed" || phase_ == "approach") {
      p.path = PathRequest::Lane; phase_ = std::isfinite(in.fork_x) ? "approach" : "armed";
      if (fork_ready && !in.lane_blocked) { phase_ = "committed"; reason_ = "fork_seen"; }
    }
    if (phase_ == "committed") {
      p.path = PathRequest::Branch; cap(p, c_.v_branch, "branch");
      if (in.branch_exit) { phase_ = "exit"; odo0_ = odo; reason_ = "branch_merge"; }
    }
    if (phase_ == "exit") {
      p.path = PathRequest::Lane; cap(p, c_.v_branch, "branch_exit");
      if (odo - odo0_ >= .30) { fork_cool_ = odo + c_.branch_cooldown_m; choice_ = 0; choice_why_.clear(); deb_.drop(cat(c_.sign_a, c_.sign_b)); set_path("LANE", "branch_done", in); }
    }
  } else if (m == "CONES") {
    p.path = PathRequest::Cones; cap(p, c_.v_cone, "cones");
    if (!in.cone_path_ok) { cap(p, 0, "cone_no_path"); if (!std::isfinite(t_stuck_)) t_stuck_ = t; } else t_stuck_ = kNaN;
    if (in.cone_exit) { set_path("LANE", "cone_exit", in); cone_block_ = odo + c_.cone_retry_m; deb_.drop(c_.cone_cues); p.path = PathRequest::Lane; }
    else if (!in.cone_corridor && odo - odo0_ > c_.cone_search_max_m) { set_path("LANE", "cone_not_found", in); cone_block_ = odo + c_.cone_retry_m; deb_.drop(c_.cone_cues); p.path = PathRequest::Lane; }
  } else if (m == "PARKING") {
    p.path = PathRequest::Parking;
    if (step_ >= c_.parking_steps.size()) { set_path("DONE", "parking_done", in); }
    else {
      auto st = c_.parking_steps[step_]; p.steer_override_us = int(st[0]);
      if (std::isfinite(step_pause_t_)) {
        cap(p, 0, "parking_pause"); p.hold_brake = true;
        if (t - step_pause_t_ >= .5 && in.speed <= c_.stopped_speed) { step_pause_t_ = kNaN; ++step_; step_odo0_ = odo; }
      } else {
        bool done = std::abs(odo - step_odo0_) >= std::abs(st[2]);
        if (st[1] > 0 && std::isfinite(in.front_obstacle_x) && in.front_obstacle_x < c_.front_x + c_.parking_front_stop_m) done = true;
        if (done) { cap(p, 0, "parking_step_done"); p.hold_brake = st[1] > 0; step_pause_t_ = t; }
        else { p.v_cap = st[1]; p.cap_source = "parking_step"; }   // 후진(음수) 허용: 주차 단계만
      }
    }
  }
  if (path_mode_ == "DONE") { p.path = PathRequest::None; cap(p, 0, "done"); p.hold_brake = true; }
}

MissionPlan MissionSequencer::update(const MissionInput& in) {
  MissionPlan p; deb_.now = in.t;
  if (in.new_det_frame) filter(in);
  if (!started_) { p.v_cap = 0; p.cap_source = "wait_start"; p.hold_brake = true; p.path_mode = "WAIT"; p.reason = "wait_start"; p.path = PathRequest::Lane; return p; }
  p.v_cap = c_.v_cruise; p.cap_source = "cruise";
  path_update(in, p);
  slow_update(in, p);
  if (path_mode_ != "PARKING" && path_mode_ != "DONE") stop_update(in, p);
  p.speed_mode = speed_mode_; p.stop_mode = stop_mode_; p.path_mode = path_mode_ == "BRANCH" ? "BRANCH:" + phase_ : path_mode_; p.reason = reason_;
  return p;
}
}  // namespace tt02
