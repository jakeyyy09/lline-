// 시각 기준 자세 이력 (r78_history 규약: 간격 gap 이하 구간만 선형보간, 외삽 금지).
#pragma once
#include <deque>
#include <mutex>
#include "tt02_core/common.hpp"

namespace tt02 {
struct PoseSample { double t = 0, odo = 0; Pose2 pose; double k = 0, speed = 0; bool valid = false; };

class PoseHistory {
 public:
  explicit PoseHistory(double span = 3.0, double gap = .12) : span_(span), gap_(gap) {}
  void push(const PoseSample& s) {
    std::lock_guard<std::mutex> l(m_);
    if (!q_.empty() && !(s.t > q_.back().t)) return;   // 역행·중복 무시 (시계 초기화 판정과 clear 는 호출자 DriveCore 가 담당)
    q_.push_back(s);
    while (q_.size() > 2 && q_.back().t - q_.front().t > span_) q_.pop_front();
  }
  bool latest(PoseSample& out) const {
    std::lock_guard<std::mutex> l(m_);
    if (q_.empty()) return false;
    out = q_.back();
    return true;
  }
  void clear() { std::lock_guard<std::mutex> l(m_); q_.clear(); }
  double latest_t() const { std::lock_guard<std::mutex> l(m_); return q_.empty() ? -1e18 : q_.back().t; }
  // t 시각 자세. 이력 범위를 벗어나거나 간격이 gap 초과면 실패.
  bool at(double t, PoseSample& out) const {
    std::lock_guard<std::mutex> l(m_);
    for (size_t i = 0; i < q_.size(); ++i) {
      if (std::abs(q_[i].t - t) < 1e-7) { out = q_[i]; return out.valid; }
      if (i + 1 < q_.size() && q_[i].t < t && t < q_[i + 1].t && q_[i + 1].t - q_[i].t <= gap_) {
        const auto &a = q_[i], &b = q_[i + 1]; double f = (t - a.t) / (b.t - a.t);
        out = a; out.t = t; out.odo = a.odo + f * (b.odo - a.odo);
        out.pose.x = a.pose.x + f * (b.pose.x - a.pose.x); out.pose.y = a.pose.y + f * (b.pose.y - a.pose.y);
        out.pose.yaw = a.pose.yaw + f * wrap(b.pose.yaw - a.pose.yaw);
        out.valid = a.valid && b.valid; return out.valid;
      }
    }
    return false;
  }
 private:
  mutable std::mutex m_; std::deque<PoseSample> q_; double span_, gap_;
};
}  // namespace tt02
