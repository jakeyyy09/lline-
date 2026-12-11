// Run80 tt02_drive: DriveCore(ROS 비의존, 폐루프 시험과 동일 코드)를 ROS2 에 연결.
// 콜백 그룹: 입력(재진입) / 계획 20 Hz / 조향 30 Hz / 제어 50 Hz 를 분리 -> 계획 지연이 안전·속도 제어를 막지 않음.
// 출발(start)과 시스템 실행을 분리: /run80/start 서비스 전에는 스로틀 중립(1500)·조향 중앙만 발행.
// start 는 센서·차선·YOLO 준비와 dry_run 여부를 확인해 거부 사유를 응답한다. stop 후 start 재출발 허용(새 세대, 이전 허가 폐기).
#include <atomic>
#include <chrono>
#include <mutex>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tt02_core/drive_core.hpp"
#include "tt02_core/scan.hpp"
#include "tt02_msgs/msg/control_state.hpp"
#include "tt02_msgs/msg/drive_state.hpp"
#include "tt02_msgs/msg/lane_observation.hpp"
#include "tt02_msgs/msg/sign_detections.hpp"

using namespace tt02;
using namespace std::chrono_literals;

static double stamp_s(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
static Polyline poly(const tt02_msgs::msg::LineXY& l) { Polyline p; size_t n = std::min(l.x.size(), l.y.size()); p.reserve(n); for (size_t i = 0; i < n; ++i) p.push_back({l.x[i], l.y[i]}); return p; }

class DriveNode : public rclcpp::Node {
 public:
  DriveNode() : Node("tt02_drive") {
    DriveConfig c = load_config();
    fp_ = c.fp;   // 차량 외곽 단일 출처 (LiDAR 자기차체 필터 = SafetySupervisor = CorridorPlanner)
    core_ = std::make_unique<DriveCore>(c);
    steer_center_ = c.steer_center_us;
    lidar_.lx = declare_parameter<double>("lidar_x", 0.17); lidar_.ly = declare_parameter<double>("lidar_y", 0.0);
    lidar_.angle_offset = declare_parameter<double>("angle_offset_deg", 180.0) * kPi / 180.;
    lidar_.inverted = declare_parameter<bool>("lidar_inverted", false);
    lidar_.self_boxes = declare_parameter<std::vector<double>>("self_boxes", std::vector<double>{});   // 실측 전 빈 값 (임의 설정 금지)
    lidar_.sensor_range_max = declare_parameter<double>("lidar_range_max_fallback", lidar_.sensor_range_max);   // LaserScan.range_max 무효일 때만
    cg_in_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    cg_plan_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cg_steer_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cg_ctrl_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions so; so.callback_group = cg_in_;
    sub_motion_ = create_subscription<std_msgs::msg::Float64MultiArray>("/vehicle/motion71", rclcpp::QoS(50), [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) { on_motion(*m); }, so);
    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { on_scan(*m); }, so);
    sub_lane_ = create_subscription<tt02_msgs::msg::LaneObservation>("/run80/lane", rclcpp::QoS(5), [this](tt02_msgs::msg::LaneObservation::ConstSharedPtr m) { on_lane(*m); }, so);
    sub_sign_ = create_subscription<tt02_msgs::msg::SignDetections>("/run80/signs", rclcpp::QoS(5), [this](tt02_msgs::msg::SignDetections::ConstSharedPtr m) { on_signs(*m); }, so);
    pub_steer_ = create_publisher<std_msgs::msg::Int32>("/cmd/steer_us", rclcpp::QoS(5));
    pub_thr_ = create_publisher<std_msgs::msg::Int32>("/cmd/throttle_us", rclcpp::QoS(5));
    pub_state_ = create_publisher<tt02_msgs::msg::DriveState>("/run80/drive_state", rclcpp::QoS(20));
    pub_ctrl_ = create_publisher<tt02_msgs::msg::ControlState>("/run80/control_state", rclcpp::QoS(50));
    // 명령 게시는 DriveCore 명령 잠금 안에서 (세대 확인 후). stop 서비스도 같은 경로로 중립 즉시 게시
    core_->set_command_sinks(
        [this](int us) { std_msgs::msg::Int32 m; m.data = us; pub_steer_->publish(m); last_steer_ = us; steer_pub_t_ = now_s(); },
        [this](int us) { std_msgs::msg::Int32 m; m.data = us; pub_thr_->publish(m); thr_pub_t_ = now_s(); });
    dry_run_ = declare_parameter<bool>("dry_run", false);   // hw_driver 와 같은 값 (launch 인자). true 면 출발 거부
    if (dry_run_) core_->set_start_block("dry_run");
    srv_start_ = create_service<std_srvs::srv::Trigger>("/run80/start", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> r) {
      StartResult s = core_->start(now_s()); r->success = s.ok; r->message = s.reason;
      RCLCPP_WARN(get_logger(), "START requested: %s (%s)", s.ok ? "accepted" : "refused", s.reason.c_str()); });
    srv_stop_ = create_service<std_srvs::srv::Trigger>("/run80/stop", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> r) {
      core_->stop("stop_service"); r->success = true; r->message = "stopped (drive permission revoked; start again to restart)"; RCLCPP_WARN(get_logger(), "STOP requested"); });
    tm_plan_ = create_wall_timer(50ms, [this] { plan(); }, cg_plan_);
    tm_steer_ = create_wall_timer(std::chrono::microseconds(int64_t(1e6 / kSteerRate)), [this] { steer(); }, cg_steer_);
    tm_ctrl_ = create_wall_timer(20ms, [this] { control(); }, cg_ctrl_);
    RCLCPP_INFO(get_logger(), "tt02_drive ready (waiting for /run80/start). plan 20 Hz, steer %.0f Hz, control 50 Hz", kSteerRate);
  }

 private:
  double now_s() { return get_clock()->now().nanoseconds() * 1e-9; }
  DriveConfig load_config() {
    DriveConfig c; MissionConfig& m = c.mission;
    auto d = [this](const char* n, double v) { return declare_parameter<double>(n, v); };
    c.fp.front = d("front_m", c.fp.front); c.fp.rear = d("rear_m", c.fp.rear); c.fp.half = d("half_width", c.fp.half);
    m.start_state = declare_parameter<std::string>("start_state", "WAIT_START");
    m.v_cruise = d("v_cruise", m.v_cruise); m.v_obstacle = d("v_obstacle", m.v_obstacle); m.v_cone = d("v_cone", m.v_cone); m.v_branch = d("v_branch", m.v_branch);
    m.v_creep = d("v_creep", m.v_creep); m.v_block = d("v_block", m.v_block); m.slow_ratio = d("slow_ratio", m.slow_ratio); m.slow_ramp_s = d("slow_ramp_s", m.slow_ramp_s);
    m.slow_cooldown_m = d("slow_cooldown_m", m.slow_cooldown_m); m.min_conf = d("min_conf", m.min_conf);
    m.confirm_frames = declare_parameter<int>("confirm_frames", m.confirm_frames); m.confirm_window = declare_parameter<int>("confirm_window", m.confirm_window);
    m.cue_trigger_x = d("cue_trigger_x", m.cue_trigger_x); m.crosswalk_trigger_x = d("crosswalk_trigger_x", m.crosswalk_trigger_x); m.slow_ground_trigger_x = d("slow_ground_trigger_x", m.slow_ground_trigger_x);
    m.crosswalk_max_y = d("crosswalk_max_y", m.crosswalk_max_y); m.stop_ref_x = d("stop_ref_x", m.stop_ref_x);   // front_x/rear_x = front_m/rear_m (단일 출처)
    m.crosswalk_margin = d("crosswalk_margin", m.crosswalk_margin); m.stop_margin = d("stop_margin", m.stop_margin); m.stop_approach_v = d("stop_approach_v", m.stop_approach_v);
    m.stop_profile_decel = d("stop_profile_decel", m.stop_profile_decel); m.stop_coast_m = d("stop_coast_m", m.stop_coast_m); m.stop_line_smooth = d("stop_line_smooth", m.stop_line_smooth);
    m.stop_line_fwd_m = d("stop_line_fwd_m", m.stop_line_fwd_m); m.stop_line_relock_m = d("stop_line_relock_m", m.stop_line_relock_m); m.stop_line_relock_tol = d("stop_line_relock_tol", m.stop_line_relock_tol);
    m.stop_line_relock_n = declare_parameter<int>("stop_line_relock_n", m.stop_line_relock_n); m.stop_arm_max_m = d("stop_arm_max_m", m.stop_arm_max_m);
    m.stop_cooldown_m = d("stop_cooldown_m", m.stop_cooldown_m); m.crosswalk_wait_s = d("crosswalk_wait_s", m.crosswalk_wait_s); m.light_check_s = d("light_check_s", m.light_check_s);
    m.branch_a_left = declare_parameter<std::string>("branch_a_side", "left") == "left";
    m.obstacle_min_conf = d("obstacle_min_conf", m.obstacle_min_conf); m.parking_trigger_x = d("parking_trigger_x", m.parking_trigger_x);
    auto steps = declare_parameter<std::vector<double>>("parking_steps_flat", std::vector<double>{});   // [steer_us, speed, dist] * N
    for (size_t i = 0; i + 2 < steps.size(); i += 3) m.parking_steps.push_back({steps[i], steps[i + 1], steps[i + 2]});
    SafetyConfig& s = c.safety;
    s.max_scan_age = d("safety_max_scan_age", s.max_scan_age); s.max_pose_age = d("safety_max_pose_age", s.max_pose_age); s.margin = d("safety_margin", s.margin);
    s.decel = d("safety_decel", s.decel); s.latency = d("safety_latency", s.latency); s.planner_timeout = d("planner_timeout", s.planner_timeout);
    s.min_beams = declare_parameter<int>("safety_min_beams", s.min_beams); s.min_valid = declare_parameter<int>("safety_min_valid", s.min_valid);
    c.road_max_age = d("road_max_age", c.road_max_age); c.road_max_m = d("road_max_m", c.road_max_m); c.start_sign_max_age = d("start_sign_max_age", c.start_sign_max_age);
    ArbiterConfig& ab = c.arbiter;   // PathArbiter 경로 전환 (G2 연결·재계획 억제)
    ab.equiv_tol = d("arbiter_equiv_tol", ab.equiv_tol); ab.blend_dk = d("arbiter_blend_dk", ab.blend_dk); ab.blend_gain = d("arbiter_blend_gain", ab.blend_gain);
    ab.equiv_age = d("arbiter_equiv_age", ab.equiv_age); ab.equiv_m = d("arbiter_equiv_m", ab.equiv_m);
    c.lane_width = d("lane_width_m", c.lane_width); c.lane_hold_m = d("lane_hold_m", c.lane_hold_m); c.lane_hold_s = d("lane_hold_s", c.lane_hold_s);
    c.path_lat_accel = d("path_lat_accel", c.path_lat_accel); c.path_decel = d("path_decel", c.path_decel); c.k_rate_max = d("k_rate_max", c.k_rate_max);
    c.arbiter.k_rate = c.k_rate_max;   // 경로 속도상한·G2 연결 공통 곡률 변화율 한계
    c.steer_center_us = declare_parameter<int>("steer_center_us", c.steer_center_us);
    SpeedPI& v = c.speed;   // Run78A speed_controller 값 (실측 근거 [실측] 표기 항목은 실차 재확인 필요)
    v.neutral = declare_parameter<int>("neutral_us", v.neutral); v.ff_offset = declare_parameter<int>("ff_offset_us", v.ff_offset);
    v.max_us = declare_parameter<int>("throttle_max_us", v.max_us); v.brake_us = declare_parameter<int>("brake_us", v.brake_us);
    v.reverse_us = declare_parameter<int>("reverse_us", v.reverse_us); v.double_tap = declare_parameter<bool>("reverse_double_tap", v.double_tap);
    v.ff_gain = d("ff_gain_us_per_mps", v.ff_gain); v.kp = d("kp", v.kp); v.ki = d("ki", v.ki); v.i_limit = d("i_limit_us", v.i_limit);
    v.brake_time = d("brake_time_s", v.brake_time); v.stall_timeout = d("stall_timeout_s", v.stall_timeout); v.accel = d("accel_mps2", v.accel);
    m.obstacle_mem_s = d("obstacle_mem_s", m.obstacle_mem_s); m.obstacle_mem_m = d("obstacle_mem_m", m.obstacle_mem_m); m.obstacle_retry_s = d("obstacle_retry_s", m.obstacle_retry_s);
    m.cone_trigger_x = d("cone_trigger_x", m.cone_trigger_x); m.cone_trigger_y = d("cone_trigger_y", m.cone_trigger_y); m.cone_search_max_m = d("cone_search_max_m", m.cone_search_max_m);
    m.cone_retry_m = d("cone_retry_m", m.cone_retry_m); m.cone_stuck_s = d("cone_stuck_s", m.cone_stuck_s); m.branch_cooldown_m = d("branch_cooldown_m", m.branch_cooldown_m);
    m.v_branch_search = d("v_branch_search", m.v_branch_search); m.branch_stop_gap = d("branch_stop_gap", m.branch_stop_gap);
    m.branch_veto_s = d("branch_veto_s", m.branch_veto_s); m.branch_veto_m = d("branch_veto_m", m.branch_veto_m);
    m.obstacle_match_conf = d("obstacle_match_conf", m.obstacle_match_conf); m.obstacle_link = d("obstacle_link", m.obstacle_link);
    c.obstacle_stop_gap = d("obstacle_stop_gap", c.obstacle_stop_gap);
    m.obstacle_return = declare_parameter<bool>("obstacle_return", m.obstacle_return);
    m.obstacle_return_tol = d("obstacle_return_tol", m.obstacle_return_tol); m.obstacle_return_margin = d("obstacle_return_margin", m.obstacle_return_margin);
    m.obstacle_return_max_m = d("obstacle_return_max_m", m.obstacle_return_max_m);
    CamObsConfig& co = c.cam_obs;   // (R3.1c) 카메라 obstacle 가상 점유
    co.enable = declare_parameter<bool>("cam_obs_enable", co.enable); co.conf = d("cam_obs_conf", co.conf);
    co.x_min = d("cam_obs_x_min", co.x_min); co.x_max = d("cam_obs_x_max", co.x_max); co.y_max = d("cam_obs_y_max", co.y_max);
    co.gate = d("cam_obs_gate", co.gate); co.min_hits = declare_parameter<int>("cam_obs_min_hits", co.min_hits); co.hit_gap_s = d("cam_obs_hit_gap_s", co.hit_gap_s);
    co.mem_s = d("cam_obs_mem_s", co.mem_s); co.half_w = d("cam_obs_half_w", co.half_w); co.depth = d("cam_obs_depth", co.depth);
    co.err0 = d("cam_obs_err0", co.err0); co.err_k = d("cam_obs_err_k", co.err_k); co.lidar_r = d("cam_obs_lidar_r", co.lidar_r); co.lidar_hold_s = d("cam_obs_lidar_hold_s", co.lidar_hold_s);
    co.plan_err_ratio = d("cam_obs_plan_err_ratio", co.plan_err_ratio);
    c.branch_min_m = d("branch_min_m", c.branch_min_m); c.branch_max_m = d("branch_max_m", c.branch_max_m);
    ConeConfig& k = c.cone;   // Run78A obstacle_gap cone_* 값
    k.w_min = d("cone_w_min", k.w_min); k.w_max = d("cone_w_max", k.w_max); k.min_pts = declare_parameter<int>("cone_min_pts", k.min_pts);
    k.link = d("cluster_link", k.link); k.clear_m = d("cone_clear_m", k.clear_m); k.auth_conf = d("cone_auth_conf", k.auth_conf);
    if (s.max_scan_age > .30 + 1e-9) throw std::runtime_error("safety_max_scan_age > 0.30 s 금지 (안전 기준 완화 금지)");
    return c;
  }
  void on_motion(const std_msgs::msg::Float64MultiArray& m) {
    if (m.data.size() < 11 || m.data[0] != 71.) return;
    MotionState s; s.rx = now_s(); s.stamp = m.data[1]; s.odo = m.data[3]; s.pose = {m.data[4], m.data[5], m.data[6]}; s.k_applied = m.data[7]; s.speed = m.data[8]; s.ok = m.data[9] > .5;
    core_->on_motion(s); last_odo_ = s.odo;
  }
  void on_scan(const sensor_msgs::msg::LaserScan& m) {
    ScanFrame f; f.stamp = stamp_s(m.header.stamp); f.rx = now_s();   // 스캔 시각 자세 결합은 DriveCore (보간만, 미도착 시 대기, 상한 scan_wait_max)
    convert_scan(lidar_, fp_, m.ranges.data(), int(m.ranges.size()), m.angle_min, m.angle_increment, f, m.range_min, m.range_max);
    { std::lock_guard<std::mutex> l(diag_mu_); diag_ = {f.stamp, f.n_beams, f.n_valid, f.n_out, f.n_self, f.n_band}; }
    core_->on_scan(f);
  }
  void on_lane(const tt02_msgs::msg::LaneObservation& m) {
    LaneFrame f; f.stamp = stamp_s(m.header.stamp); f.seq = m.seq; f.pose_ok = m.pose_ok; f.odo = m.odo; f.pose = {m.pose_x, m.pose_y, m.pose_yaw};
    f.center = poly(m.center); f.has_left = m.has_left; f.has_right = m.has_right; f.left = poly(m.left); f.right = poly(m.right);
    f.left_yellow = m.left_yellow; f.right_yellow = m.right_yellow;
    for (auto& o : m.observed) f.observed.push_back({o.kind == 1 ? 'Y' : 'D', poly(o)});
    f.stop_line_x = m.stop_line_x; f.fork_x = m.fork_x;
    core_->on_lane(f);
  }
  void on_signs(const tt02_msgs::msg::SignDetections& m) {
    SignFrame f; f.stamp = stamp_s(m.header.stamp); f.seq = m.seq;
    for (auto& d : m.dets) f.dets.push_back({d.cls, d.conf, d.x, d.y, f.stamp});
    core_->on_signs(f);
  }
  void plan() {
    double t = now_s(); PlanTelemetry p = core_->plan_tick(t);
    tt02_msgs::msg::DriveState s; s.header.stamp = rclcpp::Time(int64_t(t * 1e9)); s.path_mode = p.path_mode; s.speed_mode = p.speed_mode; s.stop_mode = p.stop_mode;
    s.reason = p.reason; s.info = p.info; s.cap_source = p.cap_source; s.path_source = p.source; s.path_arbiter = p.arbiter; s.corner_status = p.corner_status; s.avoid_reason = p.avoid_reason;
    s.v_cap = float(p.v_cap); s.plan_ms = float(p.ms); s.corner_dir = int8_t(p.corner_dir); s.lane_blocked = p.lane_blocked; s.path_ok = p.path_ok; s.started = core_->started();
    s.ready = core_->readiness(t); if (s.ready.empty()) s.ready = "ready"; s.dry_run = dry_run_;
    s.stop_odo = p.stop_odo; s.lane_seq = p.lane_seq; s.path_seq = p.path_seq; s.cone_n = p.cone_n; s.cone_passed = p.cone_passed; s.cone_width = float(p.cone_width); s.odo = last_odo_.load();
    s.path_blocked = p.path_blocked; s.block_s = float(p.block_s); s.path_block_s = float(p.path_block_s); s.road_dl = float(p.road_dl); s.road_dr = float(p.road_dr);
    s.veh_d = float(p.veh_d); s.veh_h = float(p.veh_h); s.arb_reject = p.arb_reject; s.arb_dev = float(p.arb_dev);
    for (auto& q : p.path) { s.path_x.push_back(float(q.x)); s.path_y.push_back(float(q.y)); }
    pub_state_->publish(std::move(s));
  }
  void steer() {
    SteerTelemetry st; core_->steer_tick(now_s(), nullptr, &st);   // 게시는 DriveCore sink
    steer_path_seq_ = st.path_seq; steer_motion_stamp_ = st.motion_stamp;
  }
  void control() {
    auto t0 = std::chrono::steady_clock::now(); double t = now_s(); ControlTelemetry ct;
    int us = core_->control_tick(t, &ct);   // 게시는 DriveCore sink (세대 확인)
    tt02_msgs::msg::ControlState c; c.header.stamp = rclcpp::Time(int64_t(t * 1e9)); c.v_target = float(ct.v_target); c.v_allow = float(ct.v_allow); c.speed = float(ct.speed);
    c.k_cmd = float(ct.k_cmd); c.stop_rem = float(ct.stop_rem); c.scan_age = float(ct.scan_age); c.pose_age = float(ct.pose_age); c.s_free = float(ct.s_free);
    c.throttle_us = us; c.steer_us = last_steer_; c.brake = ct.brake; c.speed_source = ct.speed_source; c.safety_reason = ct.safety_reason;
    c.thr_pub_t = thr_pub_t_; c.gen = ct.gen; c.path_seq = ct.path_seq; c.scan_stamp = ct.scan_stamp; c.motion_stamp = ct.motion_stamp;
    c.steer_pub_t = steer_pub_t_; c.steer_pub_us = last_steer_; c.steer_path_seq = steer_path_seq_; c.steer_motion_stamp = steer_motion_stamp_;
    InputStats is = core_->input_stats();
    c.motion_stale = is.motion_stale; c.clock_reset = is.clock_reset; c.scan_stale = is.scan_stale; c.scan_no_pose = is.scan_no_pose;
    c.scan_wait_timeout = is.scan_wait_timeout; c.scan_replaced = is.scan_replaced;
    { std::lock_guard<std::mutex> l(diag_mu_); c.scan_rx_stamp = diag_.stamp; c.scan_n_beams = diag_.beams; c.scan_n_valid = diag_.valid;
      c.scan_n_out = diag_.out; c.scan_n_self = diag_.self; c.scan_n_band = diag_.band; }
    c.control_ms = float(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    pub_ctrl_->publish(std::move(c));
  }
  std::unique_ptr<DriveCore> core_; bool dry_run_ = false; LidarConfig lidar_; Footprint fp_; int steer_center_ = 1730; std::atomic<int> last_steer_{1730}; std::atomic<double> last_odo_{0.};
  std::atomic<double> thr_pub_t_{kNaN}, steer_pub_t_{kNaN}, steer_motion_stamp_{kNaN}; std::atomic<uint32_t> steer_path_seq_{0};
  struct ScanDiag { double stamp = kNaN; int beams = 0, valid = 0, out = 0, self = 0, band = 0; };
  std::mutex diag_mu_; ScanDiag diag_;
  rclcpp::CallbackGroup::SharedPtr cg_in_, cg_plan_, cg_steer_, cg_ctrl_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_motion_; rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<tt02_msgs::msg::LaneObservation>::SharedPtr sub_lane_; rclcpp::Subscription<tt02_msgs::msg::SignDetections>::SharedPtr sub_sign_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr pub_steer_, pub_thr_; rclcpp::Publisher<tt02_msgs::msg::DriveState>::SharedPtr pub_state_;
  rclcpp::Publisher<tt02_msgs::msg::ControlState>::SharedPtr pub_ctrl_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_start_, srv_stop_; rclcpp::TimerBase::SharedPtr tm_plan_, tm_steer_, tm_ctrl_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv); int rc = 0;
  try { auto n = std::make_shared<DriveNode>(); rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 4); ex.add_node(n); ex.spin(); }
  catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("tt02_drive"), "%s", e.what()); rc = 1; }
  rclcpp::shutdown(); return rc;
}
