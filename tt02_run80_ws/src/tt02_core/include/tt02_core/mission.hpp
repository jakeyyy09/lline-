// 미션 계층 (Run78A mission_logic.py / stop78.py 이식 + Run80 표준 출력).
// 미션은 하드웨어·안전을 직접 바꾸지 않는다. 출력은 MissionPlan(경로 요청 + 속도 제약 + 정지 목표)뿐이다.
// - 정지 목표는 odo 좌표(정지해야 할 후륜축 주행거리)로 표현 -> 제어 주기(50 Hz)마다 현재 odo로 남은거리 계산.
// - 제동 요청은 '정지 유지(hold)'만. 충돌·센서 단절 정지는 SafetySupervisor 담당.
#pragma once
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>
#include "tt02_core/common.hpp"

namespace tt02 {


struct Detection { std::string cls; double conf = 0, x = kNaN, y = kNaN, t = 0; };

struct MissionConfig {
  double v_cruise = .5, v_obstacle = .30, v_cone = .25, v_branch = .25, v_creep = .12, v_block = .25;
  double slow_ratio = .5, slow_ramp_s = .3, slow_cooldown_m = 1.0; bool slow_line_release = true;
  double min_conf = .5; std::map<std::string, double> class_min_conf{{"no_speed_limit", .35}, {"slow_down", .4}, {"A_way", .4}, {"B_way", .4}, {"cone", .5}};
  int confirm_frames = 2, confirm_window = 3; double confirm_hold_s = .3, det_max_age_s = .3;
  std::map<std::string, int> class_confirm{{"no_speed_limit", 1}};
  double cue_trigger_x = .9, crosswalk_trigger_x = 1.25, slow_ground_trigger_x = 1.5, crosswalk_max_y = .35;
  double front_x = .31, stop_ref_x = .31, rear_x = .08;
  double crosswalk_margin = .05, stop_margin = .15, stop_approach_v = .25;
  double stop_decel = .8;          // Run78A 정지 프로파일 감속도 (참고값)
  double stop_profile_decel = .3;  // Run80 연속 감속 프로파일 [가정: 중립 감속(약 0.5 m/s^2) 이내로 설정, 실차 튜닝 필요]
  double stop_coast_m = .03, stop_line_gate_m = .15, stop_line_fwd_m = .04, stop_line_min_first_x = .6;
  double stop_line_smooth = .35;   // Run80 정지선 위치 지수평균 계수 [가정]
  double stop_line_relock_m = .8, stop_line_relock_tol = .08; int stop_line_relock_n = 2;
  double stop_arm_max_m = 3.0, stop_cooldown_m = 1.5, stopped_speed = .02, stopped_hold_s = .3, light_check_s = 1.5, crosswalk_wait_s = 2.0;
  double emergency_margin_m = .08;
  // path missions
  int fork_confirm = 2; double branch_cooldown_m = 3.0; char branch_default = 'A'; bool branch_a_left = true;
  bool branch_fallback_default = true;   // Run80: A/B 표지판 누락 시 V 확인되면 기본 방향으로 진행 (연쇄 실패 방지)
  double cone_trigger_x = 1.2, cone_trigger_y = .7, cone_search_max_m = 3.0, cone_retry_m = 1.0, cone_stuck_s = 3.0;
  double obstacle_min_conf = .3, obstacle_mem_s = 2.0, obstacle_mem_m = 3.0, obstacle_retry_s = 1.0;
  double parking_trigger_x = .6, parking_front_stop_m = .12;
  std::vector<std::array<double, 3>> parking_steps;   // steer_us, speed, distance
  std::string start_state = "WAIT_START";
  std::vector<std::string> slow_cues{"road_slow"}, crosswalk_cues{"crosswalk"}, sign_a{"A_way"}, sign_b{"B_way"}, cone_cues{"cone"},
      light_cues{"traffic_red", "traffic_yellow", "traffic_red_yellow", "traffic_green"}, green_cues{"traffic_green"},
      stop_light_cues{"traffic_red", "traffic_yellow", "traffic_red_yellow"}, parking_cues{"parking"}, obstacle_cues{"obstacle"},
      ground_cues{"road_slow", "crosswalk", "track_A", "track_B", "parking"};
};

class Debouncer {
 public:
  Debouncer(int n = 2, double hold = .3, int window = 3, std::map<std::string, int> per = {}) : n_(n), hold_(hold), win_(std::max(window, n)), per_(std::move(per)) {}
  void update(const std::set<std::string>& present, double t) { frames_.push_back(present); if ((int)frames_.size() > win_) frames_.pop_front(); t_last_ = t; }
  int count(const std::string& c) const { int k = 0; for (auto& f : frames_) k += f.count(c); return k; }
  bool confirmed(const std::vector<std::string>& cs) const { return !which(cs).empty(); }
  std::string which(const std::vector<std::string>& cs) const {
    if (now - t_last_ > hold_) return {};
    for (auto& c : cs) { auto it = per_.find(c); if (count(c) >= (it == per_.end() ? n_ : it->second)) return c; }
    return {};
  }
  void drop(const std::vector<std::string>& cs) { for (auto& f : frames_) for (auto& c : cs) f.erase(c); }
  double now = 0;
 private:
  int n_; double hold_; int win_; std::map<std::string, int> per_; std::deque<std::set<std::string>> frames_; double t_last_ = -1e18;
};

// r78_stop_update 동일. line_x 는 '촬영 시각' 차량좌표, odo 는 '촬영 시각' 주행거리(PoseHistory 보간).
class StopTracker {
 public:
  double front = .31, margin = .15, gate = .15, min_first = .6, fwd = .04, relock = 0, tol = .08; int confirm = 2;
  double smooth = 0;   // 0 = Run78A 동일(대체). 정지선 미션은 0.35 사용
  void reset() { line_x = cand_w = kNaN; line_odo = 0; cand_n = 0; }
  bool locked() const { return std::isfinite(line_x); }
  double station() const { return locked() ? line_odo + line_x : kNaN; }  // 정지선의 odo 좌표
  double pred(double odo) const { return locked() ? line_x - (odo - line_odo) : kNaN; }
  double update(double x, double odo);  // 반환: 남은거리 (NaN 없음)
  double line_x = kNaN, line_odo = 0, cand_w = kNaN; int cand_n = 0;
};

enum class PathRequest { None, Lane, Avoid, Cones, Branch, Parking };
const char* to_string(PathRequest r);

struct StopTarget {            // 정지 목표: 후륜축 odo 가 stop_odo 에 도달하면 정지
  bool active = false; double stop_odo = kNaN, approach_cap = .25; bool hold = false; std::string source;
};

struct MissionPlan {
  PathRequest path = PathRequest::None;
  double v_cap = 0;            // 미션 속도 상한 (안전/곡률 상한은 별도)
  std::string cap_source;
  StopTarget stop;
  bool hold_brake = false;     // 정지 유지 (출발 전, 정지선 대기, 완료)
  int branch_side = 0;         // +1 좌, -1 우
  bool fork_enable = false;
  int steer_override_us = 0;   // 주차 개루프 단계만 (0 = 없음)
  std::string speed_mode = "NORMAL", stop_mode = "NONE", path_mode = "WAIT", reason, info;
};

struct MissionInput {
  double t = 0, odo = 0, speed = 0;
  bool new_det_frame = false; std::vector<Detection> dets;   // 촬영 시각 기준 x,y
  double stop_line_x = kNaN, stop_line_odo = kNaN;           // 촬영 시각 정지선 거리, 촬영 시각 odo
  bool new_fork_frame = false; double fork_x = kNaN;         // V 꼭짓점 거리
  // 경로 계획기 피드백
  bool lane_blocked = false;       // 현재 차로 전방 점유 (LiDAR+카메라 융합)
  bool obstacle_match = false;     // 카메라 obstacle 지면점 ~ LiDAR 클러스터 일치
  bool avoid_active = false, avoid_done = false, avoid_path_ok = true;
  bool cone_corridor = false, cone_path_ok = true, cone_exit = false;
  bool branch_route_ok = false, branch_exit = false;
  double front_obstacle_x = kNaN;
};

class MissionSequencer {
 public:
  explicit MissionSequencer(const MissionConfig& c);
  MissionPlan update(const MissionInput& in);
  bool start();               // 출발 명령 (start 서비스)
  void force_done(const std::string& why);
  bool started() const { return started_; }
  // 기록용 상태
  std::string path_mode() const { return path_mode_; }
  const StopTracker& stop_tracker() const { return stop_trk_; }
 private:
  void filter(const MissionInput& in);
  void stop_update(const MissionInput& in, MissionPlan& p);
  void slow_update(const MissionInput& in, MissionPlan& p);
  void path_update(const MissionInput& in, MissionPlan& p);
  void set_path(const std::string& m, const std::string& why, const MissionInput& in);
  void cap(MissionPlan& p, double v, const char* src) { if (v < p.v_cap) { p.v_cap = v; p.cap_source = src; } }
  MissionConfig c_; Debouncer deb_; std::vector<Detection> dets_;
  bool started_ = false;
  // speed
  std::string speed_mode_ = "NORMAL"; double slow_cool_ = -1e18, slow_t0_ = 0, slow_mark_station_ = kNaN;
  StopTracker slow_exit_; double slow_pending_w_ = kNaN, slow_pending_t_ = -1e18; int slow_pending_n_ = 0;
  // stop
  std::string stop_mode_ = "NONE"; StopTracker stop_trk_; double stop_cool_ = -1e18, arm_odo_ = 0, t_stop_ = 0, stopped_t_ = kNaN; bool light_seen_ = false;
  // path
  std::string path_mode_ = "LANE", phase_ = "armed", why_;
  char choice_ = 0; std::string choice_why_; int fork_cnt_ = 0; double fork_cool_ = -1e18;
  double obs_odo_ = kNaN, obs_t_ = -1e18, obs_block_t_ = -1e18, t_stuck_ = kNaN, odo0_ = 0, cone_block_ = -1e18;
  size_t step_ = 0; double step_odo0_ = 0, step_pause_t_ = kNaN;
  std::string reason_ = "init";
};

// 연속 정지 속도 프로파일 (r78_stop 와 같은 식). rem: 앞범퍼+여유 기준 남은거리 [m]
double stop_profile(double rem, double cap, double creep, double coast, double decel);
}  // namespace tt02
