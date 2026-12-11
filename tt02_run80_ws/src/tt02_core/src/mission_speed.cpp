// 속도 미션: SlowZone (SpeedManager.update_zone + ConfirmedExitLine) / StopLine (StopManager). R2-A 동작 그대로 이관.
#include "tt02_core/missions.hpp"

namespace tt02 {
// ================= SlowZone =================
SlowZoneMission::SlowZoneMission(const DriveConfig& c) : c_(c) { reset(); }
void SlowZoneMission::reset() {
  mode_ = "NORMAL"; cool_ = -1e18; t0_ = 0; mark_station_ = kNaN; pend_w_ = kNaN; pend_t_ = -1e18; pend_n_ = 0;
  exit_.front = c_.mission.front_x; exit_.margin = 0; exit_.gate = .08; exit_.min_first = .48; exit_.fwd = .04; exit_.reset();
}
void SlowZoneMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission; const double odo = c.odo, limit = m.v_cruise * m.slow_ratio;
  if (mode_ == "NORMAL") {
    std::vector<Detection> marks;
    for (auto& d : b.cues.dets()) if (d.cls == "road_slow" && std::isfinite(d.x) && d.x > 0 && d.x <= m.slow_ground_trigger_x && c.t - d.t >= 0 && c.t - d.t <= m.det_max_age_s) marks.push_back(d);
    if (odo < cool_ || marks.empty() || !b.cues.confirmed({"road_slow"})) return;
    mode_ = "SLOW"; b.reason = "road_slow " + det_str(marks, {"road_slow"}); t0_ = c.t;
    exit_.reset(); pend_n_ = 0; pend_w_ = kNaN;
    double mx = 1e9; for (auto& d : marks) mx = std::min(mx, d.x);
    mark_station_ = odo + mx; b.cues.drop({"road_slow"});
  }
  if (mode_ != "SLOW") return;
  if (!m.slow_line_release) { cap(p, limit, "slow_zone"); return; }
  bool stop_pending = b.stop_pending || b.cues.confirmed(m.crosswalk_cues) || b.cues.confirmed(m.stop_light_cues);
  double line = c.new_lane ? c.new_lane->stop_line_x : kNaN, lodo = c.new_lane ? c.new_lane->odo : kNaN;
  if (std::isfinite(line) && (!std::isfinite(lodo) || lodo + line < mark_station_ + .15)) line = kNaN;
  if (stop_pending && !exit_.locked()) line = kNaN;
  if (std::isfinite(line) && exit_.locked() && std::abs(lodo + line - exit_.station()) > .10) line = kNaN;
  // update_confirmed
  double rem = kNaN; bool done = false;
  if (std::isfinite(line) && line >= .30) {
    double w = lodo + line, old = exit_.station();
    if (std::isfinite(old) && std::abs(w - old) <= .08) { pend_n_ = 0; pend_w_ = kNaN; exit_.update(line, lodo); rem = exit_.pred(odo) - exit_.front; done = true; }
    else if (line >= exit_.min_first && (!std::isfinite(old) || w > old + .12)) {
      if (std::isfinite(pend_w_) && 0 < c.t - pend_t_ && c.t - pend_t_ <= .65 && std::abs(w - pend_w_) <= .09) { ++pend_n_; pend_w_ = .5 * (w + pend_w_); }
      else { pend_n_ = 1; pend_w_ = w; }
      pend_t_ = c.t;
      if (pend_n_ >= 3) { exit_.line_x = pend_w_ - lodo; exit_.line_odo = lodo; pend_w_ = kNaN; pend_n_ = 0; }
    }
  }
  if (!done) {
    if (pend_n_ && c.t - pend_t_ <= .65) rem = kNaN;
    else { if (pend_n_) { pend_n_ = 0; pend_w_ = kNaN; } rem = exit_.locked() ? exit_.pred(odo) - exit_.front : kNaN; }
  }
  if (std::isfinite(rem) && rem <= 0 && c.t - t0_ >= m.slow_ramp_s) {
    mode_ = "NORMAL"; b.reason = "zone_end_line_passed"; cool_ = odo + m.slow_cooldown_m; exit_.reset();
  }
  if (mode_ == "SLOW") cap(p, limit, "slow_zone");
}

// ================= StopLine =================
StopLineMission::StopLineMission(const DriveConfig& c) : c_(c) { reset(); }
void StopLineMission::reset() {
  const MissionConfig& m = c_.mission;
  mode_ = "NONE"; cool_ = -1e18; arm_odo_ = 0; t_stop_ = 0; stopped_t_ = kNaN; light_seen_ = false;
  trk_.front = m.stop_ref_x; trk_.margin = m.stop_margin; trk_.gate = m.stop_line_gate_m; trk_.min_first = m.stop_line_min_first_x;
  trk_.fwd = m.stop_line_fwd_m; trk_.relock = m.stop_line_relock_m; trk_.tol = m.stop_line_relock_tol; trk_.confirm = m.stop_line_relock_n; trk_.smooth = m.stop_line_smooth;
  trk_.reset();
}
void StopLineMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission; const double t = c.t, odo = c.odo;
  if (mode_ != "NONE" && b.cues.confirmed(m.light_cues)) { light_seen_ = true; trk_.margin = m.stop_margin; }
  auto set = [&](const char* md, const std::string& why) { mode_ = md; b.reason = why; };
  if (mode_ == "NONE") {
    if (odo < cool_) return;
    bool light = b.cues.confirmed(m.stop_light_cues), cross = b.cues.confirmed(m.crosswalk_cues);
    if (light || cross) {
      trk_.reset();
      trk_.margin = (light || m.crosswalk_margin < 0) ? m.stop_margin : m.crosswalk_margin;
      arm_odo_ = odo; light_seen_ = light;
      set("ARMED", std::string(light ? "light " : "crosswalk ") + det_str(b.cues.dets(), light ? m.stop_light_cues : m.crosswalk_cues));
    }
  }
  // 촬영 시각(odo_frame) 기준 관측만 반영. 같은 관측을 현재 odo 와 짝지어 재사용하지 않음 (Run78A 샘플-홀드 결함 제거)
  const double line_x = c.new_lane ? c.new_lane->stop_line_x : kNaN, line_odo = c.new_lane ? c.new_lane->odo : kNaN;
  if ((mode_ == "ARMED" || mode_ == "STOPPING") && std::isfinite(line_x) && std::isfinite(line_odo)) trk_.update(line_x, line_odo);
  if (mode_ == "ARMED") {
    if (trk_.locked()) { char bf[64]; std::snprintf(bf, sizeof bf, "stop_line x=%.2f", trk_.line_x); set("STOPPING", bf); }
    else if (odo - arm_odo_ > m.stop_arm_max_m) { set("NONE", "no_stop_line"); return; }
    else { cap(p, m.stop_approach_v, "stop_armed"); return; }
  }
  if (mode_ == "STOPPING") {
    double stop_odo = trk_.station() - trk_.front - trk_.margin;   // 후륜축 odo 정지 목표
    StopTarget st{true, stop_odo, std::max(m.stop_approach_v, m.v_creep), false, "stop_line"};
    double rem = stop_odo - odo;
    // 정지 판정: 정지선 근처(잔여 <= coast + 관측 전진허용 fwd)에서 실제로 멈춤. 속도계획기 래치와 같은 기준 사용
    if (rem <= m.stop_coast_m) st.hold = true;
    stop_at(p, st);
    if (rem <= m.stop_coast_m + m.stop_line_fwd_m) {
      if (c.speed <= m.stopped_speed) {
        if (!std::isfinite(stopped_t_)) stopped_t_ = t;
        if (t - stopped_t_ >= m.stopped_hold_s) { t_stop_ = t; set("CHECK", "stopped"); }
      } else stopped_t_ = kNaN;
    } else stopped_t_ = kNaN;
    if (mode_ == "STOPPING") return;
  }
  auto depart = [&](const char* why) {
    set("NONE", why); cool_ = odo + m.stop_cooldown_m; trk_.reset(); stopped_t_ = kNaN; light_seen_ = false;
    b.cues.drop(cat_cls(m.crosswalk_cues, m.light_cues));
  };
  auto hold = [&] { stop_at(p, {true, odo, 0, true, "stop_wait"}); p.hold_brake = true; cap(p, 0, "stop_wait"); };
  if (mode_ == "CHECK") {
    if (light_seen_) set("WAIT_LIGHT", "light_seen");
    else if (t - t_stop_ >= m.light_check_s) set("WAIT_CROSS", "no_light");
    else { hold(); return; }
  }
  if (mode_ == "WAIT_LIGHT") { if (b.cues.confirmed(m.green_cues)) { depart("green_light"); return; } hold(); return; }
  if (mode_ == "WAIT_CROSS") { if (t - t_stop_ >= m.crosswalk_wait_s) { depart("crosswalk_wait_done"); return; } hold(); return; }
}
}  // namespace tt02
