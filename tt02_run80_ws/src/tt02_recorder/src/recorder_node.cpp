#include <iomanip>
// Run80 tt02_recorder: 실시간 경로와 분리된 비동기 기록.
// 콜백은 문자열 한 줄을 큐에 넣기만 하고, 디스크 쓰기는 별도 스레드가 수행 (큐 상한 초과 시 오래된 행부터 버리고 개수 기록).
#include <condition_variable>
#include <cstdio>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tt02_msgs/msg/control_state.hpp"
#include "tt02_msgs/msg/drive_state.hpp"
#include "tt02_msgs/msg/lane_observation.hpp"
#include "tt02_msgs/msg/sign_detections.hpp"

namespace fs = std::filesystem;
static double ts(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }
static std::string q(const std::string& s) { std::string o = "\""; for (char c : s) { if (c == '"') o += '"'; o += c; } return o + "\""; }
template <class V> static std::string join(const V& v, int prec = 3) { std::ostringstream o; o.precision(prec); o << std::fixed; for (size_t i = 0; i < v.size(); ++i) { if (i) o << ' '; o << v[i]; } return o.str(); }

class Recorder : public rclcpp::Node {
 public:
  Recorder() : Node("tt02_recorder") {
    std::string base = declare_parameter<std::string>("log_dir", "~/tt02_logs");
    if (!base.empty() && base[0] == '~') base = std::string(std::getenv("HOME") ? std::getenv("HOME") : ".") + base.substr(1);
    record_scan_ = declare_parameter<bool>("record_scan", true); record_raw_ = declare_parameter<bool>("record_raw", true);
    max_queue_ = size_t(declare_parameter<int>("max_queue", 20000));
    char buf[64]; std::time_t now = std::time(nullptr); std::strftime(buf, sizeof buf, "run80_%Y%m%d_%H%M%S", std::localtime(&now));
    dir_ = fs::path(base) / buf; fs::create_directories(dir_ / "raw");
    // 재현(Replay)용: 실행 당시 파라미터 파일 사본 보존
    std::string pf = declare_parameter<std::string>("params_file", "");
    if (!pf.empty()) { std::error_code ec; fs::copy_file(pf, dir_ / "run80.yaml", fs::copy_options::overwrite_existing, ec);
      if (ec) RCLCPP_WARN(get_logger(), "params snapshot failed: %s", ec.message().c_str()); }
    header("drive", "t,odo,started,ready,dry_run,path_mode,speed_mode,stop_mode,path_source,path_arbiter,cap_source,v_cap,plan_ms,corner_dir,corner_status,lane_blocked,path_ok,stop_odo,lane_seq,path_seq,cone_n,cone_passed,cone_width,path_blocked,block_s,path_block_s,road_dl,road_dr,veh_d,veh_h,arb_reject,arb_dev,avoid_reason,reason,info,path_x,path_y");
    header("control", "t,v_target,v_allow,speed,k_cmd,stop_rem,scan_age,pose_age,s_free,throttle_us,steer_us,brake,speed_source,safety_reason,control_ms,"
                      "thr_pub_t,gen,path_seq,scan_stamp,motion_stamp,steer_pub_t,steer_pub_us,steer_path_seq,steer_motion_stamp,"
                      "motion_stale,clock_reset,scan_stale,scan_no_pose,scan_wait_timeout,scan_replaced,"
                      "diag_scan_stamp,scan_n_beams,scan_n_valid,scan_n_out,scan_n_self,scan_n_band,speed_phase,speed_ref,ff_us,load_us,demand_us,stall_s,filtered_speed,retry_used");
    header("lane", "t_rx,stamp,seq,pose_ok,odo,x,y,yaw,has_left,has_right,left_yellow,right_yellow,n_center,n_observed,stop_line_x,fork_x,capture_age_ms,bev_ms,infer_ms,extract_ms,total_ms,frames_dropped,center_x,center_y,left_x,left_y,right_x,right_y,observed");
    header("signs", "t_rx,stamp,seq,infer_ms,capture_age_ms,cls,conf,x,y");
    header("motion", "t_rx,stamp,seq,odo,x,y,h,applied_k,speed,ok");
    header("pwm", "t_rx,start_steady,end_steady,motion_stamp,steer_rx_steady,thr_rx_steady,steer_us,throttle_us,write_ok,steer_timeout,thr_inhibited");
    header("cmd", "t_rx,topic,us");
    if (record_scan_) header("scan", "t_rx,stamp,angle_min,angle_inc,range_min,range_max,ranges");
    auto qos = rclcpp::QoS(50);
    s1_ = create_subscription<tt02_msgs::msg::DriveState>("/run80/drive_state", qos, [this](tt02_msgs::msg::DriveState::ConstSharedPtr m) {
      std::ostringstream o; o.precision(4); o << std::fixed << ts(m->header.stamp) << ',' << m->odo << ',' << m->started << ',' << q(m->ready) << ',' << m->dry_run << ',' << m->path_mode << ',' << m->speed_mode << ',' << m->stop_mode << ','
        << m->path_source << ',' << m->path_arbiter << ',' << m->cap_source << ',' << m->v_cap << ',' << m->plan_ms << ',' << int(m->corner_dir) << ',' << q(m->corner_status) << ',' << m->lane_blocked << ',' << m->path_ok << ','
        << m->stop_odo << ',' << m->lane_seq << ',' << m->path_seq << ',' << m->cone_n << ',' << m->cone_passed << ',' << m->cone_width << ','
        << m->path_blocked << ',' << m->block_s << ',' << m->path_block_s << ',' << m->road_dl << ',' << m->road_dr << ',' << m->veh_d << ',' << m->veh_h << ',' << q(m->arb_reject) << ',' << m->arb_dev << ',' << q(m->avoid_reason) << ',' << q(m->reason) << ',' << q(m->info) << ',' << join(m->path_x) << ',' << join(m->path_y); push("drive", o.str()); });
    s2_ = create_subscription<tt02_msgs::msg::ControlState>("/run80/control_state", qos, [this](tt02_msgs::msg::ControlState::ConstSharedPtr m) {
      std::ostringstream o; o.precision(4); o << std::fixed << ts(m->header.stamp) << ',' << m->v_target << ',' << m->v_allow << ',' << m->speed << ',' << m->k_cmd << ',' << m->stop_rem << ','
        << m->scan_age << ',' << m->pose_age << ',' << m->s_free << ',' << m->throttle_us << ',' << m->steer_us << ',' << m->brake << ',' << m->speed_source << ',' << q(m->safety_reason) << ',' << m->control_ms;
      o.precision(6);
      o << ',' << m->thr_pub_t << ',' << m->gen << ',' << m->path_seq << ',' << m->scan_stamp << ',' << m->motion_stamp << ',' << m->steer_pub_t << ',' << m->steer_pub_us << ','
        << m->steer_path_seq << ',' << m->steer_motion_stamp << ',' << m->motion_stale << ',' << m->clock_reset << ',' << m->scan_stale << ',' << m->scan_no_pose << ','
        << m->scan_wait_timeout << ',' << m->scan_replaced << ',' << m->scan_rx_stamp << ',' << m->scan_n_beams << ',' << m->scan_n_valid << ',' << m->scan_n_out << ','
        << m->scan_n_self << ',' << m->scan_n_band
        << ',' << m->speed_phase << ',' << m->speed_ref << ',' << m->ff_us << ',' << m->load_us << ',' << m->demand_us << ',' << m->stall_s
        << ',' << m->filtered_speed << ',' << m->retry_used;
      push("control", o.str()); });
    s3_ = create_subscription<tt02_msgs::msg::LaneObservation>("/run80/lane", rclcpp::QoS(10), [this](tt02_msgs::msg::LaneObservation::ConstSharedPtr m) {
      std::ostringstream o; o.precision(4); o << std::fixed << now_s() << ',' << ts(m->header.stamp) << ',' << m->seq << ',' << m->pose_ok << ',' << m->odo << ',' << m->pose_x << ',' << m->pose_y << ','
        << m->pose_yaw << ',' << m->has_left << ',' << m->has_right << ',' << int(m->left_yellow) << ',' << int(m->right_yellow) << ',' << m->center.x.size() << ',' << m->observed.size() << ','
        << m->stop_line_x << ',' << m->fork_x << ',' << m->capture_age_ms << ',' << m->bev_ms << ',' << m->infer_ms << ',' << m->extract_ms << ',' << m->total_ms << ',' << m->frames_dropped << ','
        << std::setprecision(7) << join(m->center.x,7) << ',' << join(m->center.y,7) << ',' << join(m->left.x,7) << ',' << join(m->left.y,7) << ',' << join(m->right.x,7) << ',' << join(m->right.y,7) << ',';
      // 관측선: kind(0 미상, 1 노란 실선, 2 흰 점선) x1 y1 x2 y2 ... 를 '|' 로 구분
      for (size_t i = 0; i < m->observed.size(); ++i) { const auto& l = m->observed[i]; if (i) o << '|'; o << int(l.kind);
        for (size_t j = 0; j < std::min(l.x.size(), l.y.size()); ++j) o << ' ' << l.x[j] << ' ' << l.y[j]; }
      push("lane", o.str()); });
    s4_ = create_subscription<tt02_msgs::msg::SignDetections>("/run80/signs", rclcpp::QoS(10), [this](tt02_msgs::msg::SignDetections::ConstSharedPtr m) {
      double t = now_s();
      if (m->dets.empty()) { std::ostringstream o; o.precision(4); o << std::fixed << t << ',' << ts(m->header.stamp) << ',' << m->seq << ',' << m->infer_ms << ',' << m->capture_age_ms << ",,,,"; push("signs", o.str()); }
      for (auto& d : m->dets) { std::ostringstream o; o.precision(4); o << std::fixed << t << ',' << ts(m->header.stamp) << ',' << m->seq << ',' << m->infer_ms << ',' << m->capture_age_ms << ',' << d.cls << ',' << d.conf << ',' << d.x << ',' << d.y; push("signs", o.str()); } });
    s5_ = create_subscription<std_msgs::msg::Float64MultiArray>("/vehicle/motion71", qos, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
      if (m->data.size() < 10) return;
      std::ostringstream o; o.precision(5); o << std::fixed << now_s(); for (int i = 1; i <= 9; ++i) o << ',' << m->data[i]; push("motion", o.str()); });
    pwm_ = create_subscription<std_msgs::msg::Float64MultiArray>("/vehicle/pwm_trace75", qos, [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
      if (m->data.size() != 10) return;
      std::ostringstream o; o.precision(6); o << std::fixed << now_s();
      for (double value : m->data) o << ',' << value;
      push("pwm", o.str());
    });
    s6_ = create_subscription<std_msgs::msg::Int32>("/cmd/steer_us", qos, [this](std_msgs::msg::Int32::ConstSharedPtr m) { cmd("steer", m->data); });
    s7_ = create_subscription<std_msgs::msg::Int32>("/cmd/throttle_us", qos, [this](std_msgs::msg::Int32::ConstSharedPtr m) { cmd("throttle", m->data); });
    if (record_scan_) s8_ = create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
      std::ostringstream o; o.precision(4); o << std::fixed << now_s() << ',' << ts(m->header.stamp) << ',' << std::setprecision(10) << m->angle_min << ',' << m->angle_increment << ',' << m->range_min << ',' << m->range_max << ',' << join(m->ranges); push("scan", o.str()); });
    if (record_raw_) s9_ = create_subscription<sensor_msgs::msg::CompressedImage>("/run80/camera/jpeg", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
      char name[64]; std::snprintf(name, sizeof name, "raw/%.3f.jpg", ts(m->header.stamp)); push_blob(name, m->data); });
    writer_ = std::thread([this] { loop(); });
    RCLCPP_INFO(get_logger(), "recording to %s", dir_.c_str());
  }
  ~Recorder() override { { std::lock_guard<std::mutex> l(mu_); stop_ = true; } cv_.notify_all(); if (writer_.joinable()) writer_.join(); }

 private:
  struct Item { std::string file, line; std::vector<uint8_t> blob; bool is_blob = false; };
  double now_s() { return get_clock()->now().nanoseconds() * 1e-9; }
  void cmd(const char* topic, int us) { std::ostringstream o; o.precision(4); o << std::fixed << now_s() << ',' << topic << ',' << us; push("cmd", o.str()); }
  void header(const std::string& f, const std::string& h) { auto& s = files_[f]; s.open(dir_ / (f + ".csv")); s << h << '\n'; }
  void enqueue(Item&& it) {
    { std::lock_guard<std::mutex> l(mu_); if (q_.size() >= max_queue_) { q_.pop_front(); ++dropped_; } q_.push_back(std::move(it)); }
    cv_.notify_one();
  }
  void push(const std::string& f, std::string line) { Item it; it.file = f; it.line = std::move(line); enqueue(std::move(it)); }
  void push_blob(const std::string& name, const std::vector<uint8_t>& d) { Item it; it.file = name; it.blob = d; it.is_blob = true; enqueue(std::move(it)); }
  void loop() {
    std::deque<Item> batch; auto last_flush = std::chrono::steady_clock::now();
    for (;;) {
      { std::unique_lock<std::mutex> l(mu_); cv_.wait_for(l, std::chrono::milliseconds(200), [&] { return stop_ || !q_.empty(); }); batch.swap(q_); if (stop_ && batch.empty()) break; }
      for (auto& it : batch) {
        if (it.is_blob) { std::ofstream o(dir_ / it.file, std::ios::binary); o.write(reinterpret_cast<const char*>(it.blob.data()), std::streamsize(it.blob.size())); continue; }
        auto f = files_.find(it.file); if (f != files_.end()) f->second << it.line << '\n';
      }
      batch.clear();
      if (std::chrono::steady_clock::now() - last_flush > std::chrono::seconds(1)) {
        for (auto& kv : files_) kv.second.flush();
        last_flush = std::chrono::steady_clock::now();
        if (dropped_) { std::ofstream o(dir_ / "dropped.txt"); o << dropped_ << '\n'; }
      }
    }
    for (auto& kv : files_) kv.second.flush();
  }
  fs::path dir_; bool record_scan_ = true, record_raw_ = true; size_t max_queue_ = 20000, dropped_ = 0;
  std::map<std::string, std::ofstream> files_;   // writer 스레드 전용 (생성자에서만 추가)
  std::mutex mu_; std::condition_variable cv_; std::deque<Item> q_; bool stop_ = false; std::thread writer_;
  rclcpp::Subscription<tt02_msgs::msg::DriveState>::SharedPtr s1_; rclcpp::Subscription<tt02_msgs::msg::ControlState>::SharedPtr s2_;
  rclcpp::Subscription<tt02_msgs::msg::LaneObservation>::SharedPtr s3_; rclcpp::Subscription<tt02_msgs::msg::SignDetections>::SharedPtr s4_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr s5_, pwm_; rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr s6_, s7_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr s8_; rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr s9_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  { auto n = std::make_shared<Recorder>(); rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(n); ex.spin(); }
  rclcpp::shutdown(); return 0;
}
