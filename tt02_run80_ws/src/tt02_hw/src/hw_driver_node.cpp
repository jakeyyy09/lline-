// TT-02 hardware driver node
//  - PCA9685: steering (CH0) / ESC (CH2) PWM output with command watchdog
//  - X1 single-channel encoder (GPIO 50, rising edge): count, distance, speed
// Based on tools/hw_tests/*.c (same register sequence, same GPIO ABI).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/int64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "motion71.hpp"

extern "C" {
#include "tt02_hw/encoder_x1.h"
#include "tt02_hw/pca9685.h"
}

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

class HwDriverNode : public rclcpp::Node
{
public:
  HwDriverNode() : Node("hw_driver")
  {
    i2c_dev_ = declare_parameter<std::string>("i2c_device", "/dev/i2c-7");
    i2c_addr_ = declare_parameter<int>("i2c_address", 0x40);
    prescale_ = declare_parameter<int>("prescale", 60);
    steer_ch_ = declare_parameter<int>("steer_channel", 0);
    esc_ch_ = declare_parameter<int>("esc_channel", 2);
    steer_center_ = declare_parameter<int>("steer_center_us", 1762);
    steer_min_ = declare_parameter<int>("steer_min_us", 1525);
    steer_max_ = declare_parameter<int>("steer_max_us", 2010);
    neutral_ = declare_parameter<int>("neutral_us", 1500);
    thr_min_ = declare_parameter<int>("throttle_min_us", 1300);
    thr_max_ = declare_parameter<int>("throttle_max_us", 1750);
    gpiochip_ = declare_parameter<std::string>("gpio_chip", "/dev/gpiochip0");
    enc_line_ = declare_parameter<int>("encoder_line", 50);
    cpm_ = declare_parameter<double>("counts_per_meter", 286.75);
    odom_scale_ = declare_parameter<double>("odom_scale", 1.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout_s", 0.3);
    speed_window_ = declare_parameter<double>("speed_window_s", 0.12);
    zero_speed_after_ = declare_parameter<double>("zero_speed_after_s", 0.3);
    const double rate = declare_parameter<double>("publish_rate_hz", 50.0);
    dry_run_ = declare_parameter<bool>("dry_run", false);

    if (!dry_run_) {
      pwm_fd_ = pca9685_open(i2c_dev_.c_str(), i2c_addr_, prescale_, steer_ch_,
                             steer_center_, esc_ch_, neutral_);
      if (pwm_fd_ < 0) {
        throw std::runtime_error("PCA9685 init failed (" + i2c_dev_ + "): " +
                                 std::strerror(errno));
      }
      enc_fd_ = encoder_open(gpiochip_.c_str(), enc_line_, "tt02_hw_encoder");
      if (enc_fd_ < 0) {
        write_safe();
        throw std::runtime_error("Encoder GPIO request failed (" + gpiochip_ +
                                 " line " + std::to_string(enc_line_) +
                                 "): " + std::strerror(errno));
      }
      enc_thread_ = std::thread([this] { encoder_loop(); });
    } else {
      RCLCPP_WARN(get_logger(), "dry_run: no I2C/GPIO access");
    }

    steer_cmd_ = steer_center_;
    thr_cmd_ = neutral_;
    last_steer_rx_ = last_thr_rx_ = Clock::now() - 10s;

    sub_steer_ = create_subscription<std_msgs::msg::Int32>(
      "/cmd/steer_us", 10, [this](std_msgs::msg::Int32::SharedPtr m) {
        steer_cmd_ = std::clamp<int>(m->data, steer_min_, steer_max_);
        last_steer_rx_ = Clock::now();
      });
    sub_thr_ = create_subscription<std_msgs::msg::Int32>(
      "/cmd/throttle_us", 10, [this](std_msgs::msg::Int32::SharedPtr m) {
        thr_cmd_ = std::clamp<int>(m->data, thr_min_, thr_max_);
        last_thr_rx_ = Clock::now();
      });

    pub_speed_ = create_publisher<std_msgs::msg::Float32>("/vehicle/speed", 10);
    pub_dist_ = create_publisher<std_msgs::msg::Float64>("/vehicle/distance", 10);
    pub_motion_ = create_publisher<std_msgs::msg::Float64MultiArray>("/vehicle/motion71", 30);
    pub_pwm75_=create_publisher<std_msgs::msg::Float64MultiArray>("/vehicle/pwm_trace75",10);
    pub_count_ = create_publisher<std_msgs::msg::Int64>("/vehicle/encoder_count", 10);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this] { on_timer(); });

    RCLCPP_INFO(get_logger(),
                "hw_driver ready: steer %d..%d (center %d), throttle %d..%d (neutral %d)",
                steer_min_, steer_max_, steer_center_, thr_min_, thr_max_, neutral_);
  }

  ~HwDriverNode() override
  {
    running_ = false;
    if (enc_thread_.joinable()) enc_thread_.join();
    write_safe();
    encoder_close(enc_fd_);
    pca9685_close(pwm_fd_);
  }

private:
  void write_safe()
  {
    if (pwm_fd_ < 0) return;
    if (pca9685_pulse(pwm_fd_, esc_ch_, neutral_) < 0) {
      RCLCPP_FATAL(get_logger(), "NEUTRAL WRITE FAILED - CUT MOTOR POWER");
    }
    pca9685_pulse(pwm_fd_, steer_ch_, steer_center_);
  }

  void encoder_loop()
  {
    while (running_) {
      int n = encoder_read_edges(enc_fd_, 20);
      if (n < 0) {
        enc_error_ = true;
        RCLCPP_ERROR(get_logger(), "encoder read error: %s", std::strerror(errno));
        std::this_thread::sleep_for(100ms);
        continue;
      }
      if (n > 0) {
        count_ += n;
        std::lock_guard<std::mutex> lk(edge_mtx_);
        last_edge_ = Clock::now();
      }
    }
  }

  void on_timer()
  {
    const auto now = Clock::now();
    const auto age = [&](Clock::time_point t) {
      return std::chrono::duration<double>(now - t).count();
    };

    // --- Command watchdog: stale throttle -> neutral, stale steer -> center
    int thr = thr_cmd_;
    int steer = steer_cmd_;
    if (age(last_thr_rx_) > cmd_timeout_ || enc_error_) thr = neutral_;
    if (age(last_steer_rx_) > cmd_timeout_) steer = steer_center_;
    if(motion_epoch_==0.) motion_epoch_=get_clock()->now().nanoseconds()*1e-9;
    bool pwm_ok=true;
    const auto pwm_start75=Clock::now();
    if (pwm_fd_ >= 0) {
      if (pca9685_pulse(pwm_fd_, esc_ch_, thr) < 0 ||
          pca9685_pulse(pwm_fd_, steer_ch_, steer) < 0) {
        pwm_ok=false;
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "PWM write failed: %s",
                              std::strerror(errno));
      }
    }

    const auto pwm_done75=Clock::now();


    // --- Encoder: speed over sliding window (no direction sensing)
    const int64_t c = count_.load();
    const double measured_stamp = get_clock()->now().nanoseconds()*1e-9;
    hist_.emplace_back(now, c);
    while (hist_.size() > 2 && age(hist_.front().first) > speed_window_) hist_.pop_front();
    double speed = 0.0;
    const double dt = age(hist_.front().first);
    if (dt > 1e-3) speed = (c - hist_.front().second) / dt / cpm_ * odom_scale_;
    {
      std::lock_guard<std::mutex> lk(edge_mtx_);
      if (age(last_edge_) > zero_speed_after_) speed = 0.0;
    }

    std_msgs::msg::Float32 s; s.data = static_cast<float>(speed);
    std_msgs::msg::Float64 d; d.data = c / cpm_ * odom_scale_;
    std_msgs::msg::Int64 k; k.data = c;
    // Stamp the encoder snapshot, not subscriber delivery time.  Previous
    // applied PWM approximates curvature over the interval (no IMU feedback).
    const double applied_k=motion71::curvature(steer,steer_center_,steer_min_,steer_max_);
    const bool motion_ok=motion_.update(d.data,measured_stamp,last_applied_k_,pwm_ok&&!enc_error_);
    last_applied_k_=applied_k;
    std_msgs::msg::Float64MultiArray motion;
    motion.data={71.,measured_stamp,double(++motion_seq_),d.data,motion_.x,motion_.y,motion_.h,applied_k,speed,motion_ok?1.:0.,motion_epoch_};
    pub_motion_->publish(motion);
    pub_speed_->publish(s);
    pub_dist_->publish(d);
    pub_count_->publish(k);
    if(pub_pwm75_->get_subscription_count()>0){
      const auto seconds=[](Clock::time_point t){return std::chrono::duration<double>(t.time_since_epoch()).count();};
      std_msgs::msg::Float64MultiArray trace;
      trace.data={seconds(pwm_start75),seconds(pwm_done75),measured_stamp,
                  seconds(last_steer_rx_),seconds(last_thr_rx_),double(steer),double(thr),
                  pwm_fd_>=0&&pwm_ok?1.:0.,age(last_steer_rx_)>cmd_timeout_?1.:0.,
                  (age(last_thr_rx_)>cmd_timeout_||enc_error_)?1.:0.};
      pub_pwm75_->publish(trace);
    }
  }

  // params
  std::string i2c_dev_, gpiochip_;
  int i2c_addr_, prescale_, steer_ch_, esc_ch_, steer_center_, steer_min_, steer_max_;
  int neutral_, thr_min_, thr_max_, enc_line_;
  double cpm_, odom_scale_, cmd_timeout_, speed_window_, zero_speed_after_;
  bool dry_run_;

  int pwm_fd_{-1}, enc_fd_{-1};
  std::atomic<bool> running_{true}, enc_error_{false};
  std::atomic<int64_t> count_{0};
  std::atomic<int> steer_cmd_, thr_cmd_;
  std::mutex edge_mtx_;
  Clock::time_point last_edge_{Clock::now() - 10s};
  Clock::time_point last_steer_rx_, last_thr_rx_;
  std::deque<std::pair<Clock::time_point, int64_t>> hist_;
  std::thread enc_thread_;

  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_steer_, sub_thr_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_speed_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_dist_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr pub_count_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_motion_,pub_pwm75_;
  motion71::State motion_; double last_applied_k_=0.; uint64_t motion_seq_=0; double motion_epoch_=0.;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<HwDriverNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("hw_driver"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
