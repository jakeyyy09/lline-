// Run80 tt02_perception: 카메라(V4L2 MJPEG) -> BEV -> YOLO 사이드카(차선 seg/표지판) -> C++ 후처리 -> typed 메시지.
// 스레드: capture(최신 프레임만) / infer(GPU 요청 직렬화: 차선 매 프레임, 표지판 <= sign_rate_hz) / post(차선 후처리·발행).
// 기록용 원본 JPEG 는 디코딩 전 바이트를 raw_hz 로만 발행 (재인코딩 없음, 기록은 별도 노드).
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <unistd.h>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <thread>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tt02_core/bev.hpp"
#include "tt02_core/lane.hpp"
#include "tt02_core/pose_history.hpp"
#include "tt02_msgs/msg/lane_observation.hpp"
#include "tt02_msgs/msg/sign_detections.hpp"
#include "yolo_ipc.hpp"

using namespace tt02;
using Clock = std::chrono::steady_clock;
static double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

struct Frame { cv::Mat bgr; std::vector<uchar> jpeg; double stamp = 0; uint64_t seq = 0; };
struct LaneJob { Frame f; cv::Mat bev; std::vector<cv::Mat> raw_masks; std::vector<std::string> names; double bev_ms = 0, infer_ms = 0; Clock::time_point t0; };

class PerceptionNode : public rclcpp::Node {
 public:
  PerceptionNode() : Node("tt02_perception") {
    dev_ = declare_parameter<std::string>("video_device", "/dev/video0");
    fps_ = declare_parameter<double>("fps", 30.0);
    std::string calib = expand(declare_parameter<std::string>("bev_calib_yml", "~/.ros/tt02_bev_20261208.yml"));
    double bev_x_max = declare_parameter<double>("bev_x_max", 1.80);
    // (R4.2b) 원본 영상이 덮는 측방 지면까지 BEV 유효 영역 확장 (false = 보정 valid mask 만)
    const bool bev_full_fov = declare_parameter<bool>("bev_full_fov", true);
    max_age_ = declare_parameter<double>("max_capture_age_s", 0.30);
    sign_period_ = 1.0 / std::max(0.1, declare_parameter<double>("sign_rate_hz", 10.0));
    sign_conf_ = declare_parameter<double>("sign_conf", 0.25);
    obstacle_conf_ = declare_parameter<double>("obstacle_detect_conf", 0.15);
    max_ground_x_ = declare_parameter<double>("max_ground_x", 3.0);
    yellow_classes_ = declare_parameter<std::vector<std::string>>("yellow_classes", {"lane"});
    raw_period_ = 1.0 / std::max(0.1, declare_parameter<double>("raw_hz", 5.0));
    sock_path_ = declare_parameter<std::string>("yolo_socket", "/tmp/tt02_run80_yolo.sock");
    shm_name_ = declare_parameter<std::string>("yolo_shm", "tt02_run80_yolo");
    stop_thresh_ = declare_parameter<int>("stop_white_thresh", 170);
    stop_fill_ = declare_parameter<double>("stop_min_fill", 0.7);
    stop_band_ = declare_parameter<double>("stop_band_m", 0.20);
    stop_thick_ = declare_parameter<double>("stop_max_thick_m", 0.10);
    LaneParams lp;
    lp.lane_width = declare_parameter<double>("lane_width_m", 0.52);
    lp.row_step = declare_parameter<int>("row_step", 10);
    lp.inner_follow = declare_parameter<bool>("inner_follow", true);
    lp.inner_offset_m = declare_parameter<double>("inner_offset_m", 0.25);
    lp.corner_deg = declare_parameter<double>("corner_deg", 15.0);
    lp.outer_offset_m = declare_parameter<double>("outer_offset_m", 0.40);
    lp.outer_corner_offset_m = declare_parameter<double>("outer_corner_offset_m", 0.30);
    lp.ff_x_max = declare_parameter<double>("ff_x_max", 1.05);
    lp.ff_min_len_m = declare_parameter<double>("ff_min_len_m", 0.4);
    lp.zig_win_m = declare_parameter<double>("zig_win_m", 0.30);
    lp.dash_gap_m = declare_parameter<double>("dash_gap_m", 0.30);
    BevCalib c; std::string err;
    if (!c.load(calib, &err) || !proj_.init(c, bev_x_max, &err, bev_full_fov)) throw std::runtime_error("BEV calibration: " + err);
    extractor_ = std::make_unique<LaneExtractor>(lp, proj_.geometry());
    pub_lane_ = create_publisher<tt02_msgs::msg::LaneObservation>("/run80/lane", rclcpp::QoS(5));
    pub_sign_ = create_publisher<tt02_msgs::msg::SignDetections>("/run80/signs", rclcpp::QoS(5));
    pub_raw_ = create_publisher<sensor_msgs::msg::CompressedImage>("/run80/camera/jpeg", rclcpp::SensorDataQoS());
    sub_motion_ = create_subscription<std_msgs::msg::Float64MultiArray>("/vehicle/motion71", rclcpp::QoS(50),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr m) {
        if (m->data.size() < 11 || m->data[0] != 71.) return;
        PoseSample s; s.t = m->data[1]; s.odo = m->data[3]; s.pose = {m->data[4], m->data[5], m->data[6]}; s.k = m->data[7]; s.speed = m->data[8]; s.valid = m->data[9] > .5;
        hist_.push(s);
      });
    running_ = true;
    th_cap_ = std::thread([this] { capture_loop(); });
    th_inf_ = std::thread([this] { infer_loop(); });
    th_post_ = std::thread([this] { post_loop(); });
    RCLCPP_INFO(get_logger(), "perception ready: BEV %dx%d x_max %.2f, sign %.1f Hz", proj_.width(), proj_.height(), bev_x_max, 1.0 / sign_period_);
  }
  ~PerceptionNode() override {
    running_ = false; cv_frame_.notify_all(); cv_post_.notify_all();
    for (auto* t : {&th_cap_, &th_inf_, &th_post_}) if (t->joinable()) t->join();
    if (shm_) munmap(shm_, tt02ipc::kTotal);
    if (sock_ >= 0) close(sock_);
  }

 private:
  static std::string expand(std::string p) { if (!p.empty() && p[0] == '~') { const char* h = getenv("HOME"); if (h) p = std::string(h) + p.substr(1); } return p; }
  double now_s() { return get_clock()->now().nanoseconds() * 1e-9; }

  void capture_loop() {
    while (running_) {
      cv::VideoCapture cap(dev_, cv::CAP_V4L2);
      if (!cap.isOpened()) { RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "camera open failed: %s", dev_.c_str()); std::this_thread::sleep_for(std::chrono::milliseconds(500)); continue; }
      cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
      cap.set(cv::CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv::CAP_PROP_FRAME_HEIGHT, 720); cap.set(cv::CAP_PROP_FPS, fps_);
      cap.set(cv::CAP_PROP_BUFFERSIZE, 1); cap.set(cv::CAP_PROP_CONVERT_RGB, 0);   // 원본 MJPEG 바이트 획득
      cv::Mat raw; double last_raw_pub = 0;
      while (running_ && cap.grab()) {
        double stamp = now_s();
        if (!cap.retrieve(raw) || raw.empty()) continue;
        Frame f; f.stamp = stamp;
        if (raw.rows == 1 || raw.cols == 1) { f.jpeg.assign(raw.datastart, raw.dataend); f.bgr = cv::imdecode(raw, cv::IMREAD_COLOR); }
        else f.bgr = raw.clone();   // 백엔드가 이미 디코딩한 경우
        if (f.bgr.cols != 1280 || f.bgr.rows != 720) { RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "resolution %dx%d (1280x720 required)", f.bgr.cols, f.bgr.rows); continue; }
        if (!f.jpeg.empty() && stamp - last_raw_pub >= raw_period_ && pub_raw_->get_subscription_count() > 0) {
          sensor_msgs::msg::CompressedImage m; m.header.stamp = rclcpp::Time(int64_t(stamp * 1e9)); m.header.frame_id = "camera"; m.format = "jpeg"; m.data = f.jpeg;
          pub_raw_->publish(std::move(m)); last_raw_pub = stamp;
        }
        { std::lock_guard<std::mutex> l(mu_frame_); f.seq = ++frame_seq_; if (latest_.seq && !taken_) ++dropped_; latest_ = std::move(f); taken_ = false; }
        cv_frame_.notify_one();
      }
      RCLCPP_ERROR(get_logger(), "camera stream ended; reopening");
    }
  }

  bool ensure_ipc() {
    if (sock_ >= 0 && shm_) return true;
    if (sock_ >= 0) { close(sock_); sock_ = -1; }
    int fd = open(("/dev/shm/" + shm_name_).c_str(), O_RDWR);
    if (fd < 0) return false;
    void* p = mmap(nullptr, tt02ipc::kTotal, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0); close(fd);
    if (p == MAP_FAILED) return false;
    auto* h = static_cast<tt02ipc::Header*>(p);
    if (h->magic != tt02ipc::kMagic || h->version != tt02ipc::kVersion || h->total != tt02ipc::kTotal) { munmap(p, tt02ipc::kTotal); return false; }
    int s = socket(AF_UNIX, SOCK_SEQPACKET, 0); sockaddr_un a{}; a.sun_family = AF_UNIX; std::strncpy(a.sun_path, sock_path_.c_str(), sizeof(a.sun_path) - 1);
    if (connect(s, (sockaddr*)&a, sizeof a) != 0) { close(s); munmap(p, tt02ipc::kTotal); return false; }
    timeval tv{0, 400000}; setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    shm_ = static_cast<uint8_t*>(p); sock_ = s;
    auto split = [](const char* b) { std::vector<std::string> v; std::string cur; for (const char* q = b; *q; ++q) { if (*q == '\n') { v.push_back(cur); cur.clear(); } else cur += *q; } if (!cur.empty()) v.push_back(cur); return v; };
    lane_names_ = split(h->lane_names); sign_names_ = split(h->sign_names);
    RCLCPP_INFO(get_logger(), "YOLO sidecar connected: %zu lane classes, %zu sign classes", lane_names_.size(), sign_names_.size());
    return true;
  }
  bool request(char type, uint32_t seq, double stamp, int w, int h, tt02ipc::Reply& rep) {
    tt02ipc::Request q{type, seq, stamp, uint32_t(w), uint32_t(h)};
    if (send(sock_, &q, sizeof q, 0) != (ssize_t)sizeof q) { drop_ipc(); return false; }
    for (;;) {
      ssize_t n = recv(sock_, &rep, sizeof rep, 0);
      if (n != (ssize_t)sizeof rep) { drop_ipc(); return false; }
      if (rep.type == type && rep.seq == seq) return rep.status == 0;
    }
  }
  void drop_ipc() { if (sock_ >= 0) close(sock_); sock_ = -1; if (shm_) munmap(shm_, tt02ipc::kTotal); shm_ = nullptr; RCLCPP_WARN(get_logger(), "YOLO sidecar disconnected"); }

  void infer_loop() {
    uint32_t seq = 0; double last_sign = 0; cv::Mat bev;
    while (running_) {
      Frame f;
      { std::unique_lock<std::mutex> l(mu_frame_); cv_frame_.wait_for(l, std::chrono::milliseconds(200), [&] { return !running_ || (latest_.seq && !taken_); });
        if (!running_) return;
        if (!latest_.seq || taken_) continue;
        f = latest_; taken_ = true; }
      if (!ensure_ipc()) { RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for YOLO sidecar"); std::this_thread::sleep_for(std::chrono::milliseconds(200)); continue; }
      double age = now_s() - f.stamp;
      if (age < 0 || age > max_age_) { ++stale_; continue; }
      auto t0 = Clock::now();
      proj_.warp(f.bgr, bev); double bev_ms = ms_since(t0);
      size_t nb = bev.total() * bev.elemSize();
      std::memcpy(shm_ + tt02ipc::kLaneImg, bev.data, nb);
      tt02ipc::Reply rep{}; auto ti = Clock::now();
      if (!request('L', ++seq, f.stamp, bev.cols, bev.rows, rep)) continue;
      LaneJob job; job.f = f; job.bev = bev.clone(); job.bev_ms = bev_ms; job.infer_ms = ms_since(ti); job.t0 = t0;
      const float* meta = reinterpret_cast<const float*>(shm_ + tt02ipc::kLaneMeta);
      for (uint32_t i = 0; i < rep.n; ++i) {
        job.raw_masks.emplace_back(cv::Mat(int(rep.mh), int(rep.mw), CV_8U, shm_ + tt02ipc::kLaneMask + uint64_t(i) * rep.mh * rep.mw).clone());
        int c = int(meta[2 * i]);   // 클래스명은 추론 스레드(ensure_ipc 와 같은 스레드)에서 확정해 작업에 복사 -> 재연결 중 후처리 스레드와 공유 없음
        job.names.push_back((c >= 0 && c < (int)lane_names_.size()) ? lane_names_[c] : "");
      }
      { std::lock_guard<std::mutex> l(mu_post_); if (post_pending_) ++post_dropped_; post_job_ = std::move(job); post_pending_ = true; }
      cv_post_.notify_one();
      // 표지판: 주기 제한, 같은 프레임 (차선 처리 직후 GPU 사용)
      if (f.stamp - last_sign >= sign_period_ && now_s() - f.stamp <= max_age_) {
        last_sign = f.stamp; auto ts = Clock::now();
        std::memcpy(shm_ + tt02ipc::kSignImg, f.bgr.data, f.bgr.total() * f.bgr.elemSize());
        if (request('S', ++seq, f.stamp, f.bgr.cols, f.bgr.rows, rep)) publish_signs(f, rep, ms_since(ts));
      }
    }
  }

  void publish_signs(const Frame& f, const tt02ipc::Reply& rep, double ms) {
    tt02_msgs::msg::SignDetections out; out.header.stamp = rclcpp::Time(int64_t(f.stamp * 1e9)); out.header.frame_id = "base_link";
    out.seq = ++sign_seq_; out.infer_ms = float(ms); out.capture_age_ms = float((now_s() - f.stamp) * 1000.);
    const float* b = reinterpret_cast<const float*>(shm_ + tt02ipc::kSignRes);
    for (uint32_t i = 0; i < rep.n; ++i) {
      const float* r = b + 6 * i; int c = int(r[5]);
      std::string name = (c >= 0 && c < (int)sign_names_.size()) ? sign_names_[c] : std::to_string(c);
      if (r[4] < (name == "obstacle" ? obstacle_conf_ : sign_conf_)) continue;   // 원본 클래스별 임계
      tt02_msgs::msg::SignDetection d; d.cls = name; d.conf = r[4]; d.bbox = {r[0], r[1], r[2], r[3]};
      double gx, gy; d.x = d.y = std::numeric_limits<float>::quiet_NaN();
      if (proj_.image_px_to_vehicle(.5 * (r[0] + r[2]), r[3], gx, gy) && gx > 0 && gx < max_ground_x_) { d.x = float(gx); d.y = float(gy); }
      out.dets.push_back(std::move(d));
    }
    pub_sign_->publish(std::move(out));
  }

  static tt02_msgs::msg::LineXY line(const Polyline& p, uint8_t kind = 0) {
    tt02_msgs::msg::LineXY l; l.kind = kind; l.x.reserve(p.size()); l.y.reserve(p.size());
    for (auto& q : p) { l.x.push_back(float(q.x)); l.y.push_back(float(q.y)); }
    return l;
  }

  void post_loop() {
    const cv::Mat& valid = proj_.valid_mask(); const BevGeometry g = proj_.geometry();
    while (running_) {
      LaneJob job;
      { std::unique_lock<std::mutex> l(mu_post_); cv_post_.wait_for(l, std::chrono::milliseconds(200), [&] { return !running_ || post_pending_; });
        if (!running_) return;
        if (!post_pending_) continue;
        job = std::move(post_job_); post_pending_ = false; }
      auto te = Clock::now();
      std::vector<cv::Mat> inst; cv::Mat ymask = cv::Mat::zeros(g.h, g.w, CV_8U);
      for (size_t i = 0; i < job.raw_masks.size(); ++i) {
        cv::Mat m = raster_lane_mask(job.raw_masks[i], g.h, g.w); cv::bitwise_and(m, valid, m);
        inst.push_back(m);
        const std::string& name = job.names[i];
        if (std::find(yellow_classes_.begin(), yellow_classes_.end(), name) != yellow_classes_.end()) cv::bitwise_or(ymask, m, ymask);
      }
      LaneResult r = extractor_->extract(inst, ymask, "center", job.f.stamp, true);   // TT02_UNIFIED_TRACKING=1 과 동일 (geometry_only)
      cv::Mat gray; cv::cvtColor(job.bev, gray, cv::COLOR_BGR2GRAY);
      double sx = detect_stop_line(gray, r.has_left ? &r.left.kxy() : nullptr, r.has_right ? &r.right.kxy() : nullptr, valid, g,
                                   extractor_->lane_width(), stop_thresh_, stop_band_, stop_fill_, 3, stop_thick_);
      auto fork = find_fork(ymask, g);
      tt02_msgs::msg::LaneObservation o;
      o.header.stamp = rclcpp::Time(int64_t(job.f.stamp * 1e9)); o.header.frame_id = "base_link"; o.seq = ++lane_seq_;
      PoseSample ps; o.pose_ok = hist_.at(job.f.stamp, ps) && ps.valid;
      if (o.pose_ok) { o.odo = ps.odo; o.pose_x = ps.pose.x; o.pose_y = ps.pose.y; o.pose_yaw = ps.pose.yaw; }
      o.center = line(r.path);
      o.has_left = r.has_left; o.has_right = r.has_right;
      if (r.has_left) { o.left = line(r.left.xy); o.left_yellow = int8_t(extractor_->yellow(r.left.kxy())); } else o.left_yellow = -1;
      if (r.has_right) { o.right = line(r.right.xy); o.right_yellow = int8_t(extractor_->yellow(r.right.kxy())); } else o.right_yellow = -1;
      for (auto& ob : r.observed) o.observed.push_back(line(ob.xy, ob.kind == 'Y' ? 1 : 2));
      o.stop_line_x = std::isfinite(sx) ? float(sx) : std::numeric_limits<float>::quiet_NaN();
      o.fork_x = fork ? float(fork->apex.x) : std::numeric_limits<float>::quiet_NaN();
      o.info = r.info; o.corner_dir = int8_t(r.cdir);
      o.bev_ms = float(job.bev_ms); o.infer_ms = float(job.infer_ms); o.extract_ms = float(ms_since(te)); o.total_ms = float(ms_since(job.t0));
      o.capture_age_ms = float((now_s() - job.f.stamp) * 1000.); o.frames_dropped = uint32_t(dropped_ + stale_ + post_dropped_);
      pub_lane_->publish(std::move(o));
    }
  }

  std::string dev_, sock_path_, shm_name_; double fps_, max_age_, sign_period_, sign_conf_, obstacle_conf_, max_ground_x_, raw_period_;
  int stop_thresh_; double stop_fill_, stop_band_, stop_thick_; std::vector<std::string> yellow_classes_, lane_names_, sign_names_;   // lane/sign_names_: 추론 스레드 전용
  BevProjector proj_; std::unique_ptr<LaneExtractor> extractor_; PoseHistory hist_;
  rclcpp::Publisher<tt02_msgs::msg::LaneObservation>::SharedPtr pub_lane_; rclcpp::Publisher<tt02_msgs::msg::SignDetections>::SharedPtr pub_sign_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_raw_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_motion_;
  std::atomic<bool> running_{false}; std::thread th_cap_, th_inf_, th_post_;
  std::mutex mu_frame_, mu_post_; std::condition_variable cv_frame_, cv_post_;
  Frame latest_; bool taken_ = true; uint64_t frame_seq_ = 0; LaneJob post_job_; bool post_pending_ = false;
  std::atomic<uint64_t> dropped_{0}, stale_{0}, post_dropped_{0}; uint32_t lane_seq_ = 0, sign_seq_ = 0;
  int sock_ = -1; uint8_t* shm_ = nullptr;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv); int rc = 0;
  try { auto n = std::make_shared<PerceptionNode>(); rclcpp::executors::SingleThreadedExecutor ex; ex.add_node(n); ex.spin(); }
  catch (const std::exception& e) { RCLCPP_FATAL(rclcpp::get_logger("tt02_perception"), "%s", e.what()); rc = 1; }
  rclcpp::shutdown(); return rc;
}
