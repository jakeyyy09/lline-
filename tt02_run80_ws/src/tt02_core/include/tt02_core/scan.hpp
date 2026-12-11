// LiDAR 스캔 -> 차량좌표 점군. ROI·자기차체 마스크 적용. 시각과 그 시각 자세를 함께 보관.
#pragma once
#include <memory>
#include <string>
#include "tt02_core/common.hpp"
#include "tt02_core/vehicle.hpp"

namespace tt02 {
struct LidarConfig {
  double lx = .17, ly = 0., angle_offset = kPi;  // lidar_x, lidar_y, angle_offset_deg=180
  bool inverted = false;
  double rmin = .05, rmax = 6.0;
  double roi_x0 = -.30, roi_x1 = 2.5, roi_y0 = -1.0, roi_y1 = 1.0;
  double self_tol = .02;                     // footprint + tol 내부 점 제거 (기존 drop_self_points 와 동일)
  std::vector<double> self_boxes;            // [x0,x1,y0,y1]*N 차체 부착물 고정 반사 (Run78A 로그에서 도출)
};

struct ScanFrame {
  double stamp = kNaN;      // 스캔 시각 (ROS time)
  Pose2 pose;               // 그 시각 odom 자세 (DriveCore 가 PoseHistory 보간으로 결합, 외삽 없음)
  double odo = 0;
  bool pose_ok = false;
  Polyline pts;             // 차량좌표 (stamp 시점)
  int n_raw = 0, n_self = 0;
  int n_beams = 0, n_valid = 0;   // 전체 광선 수, 반사 있는 광선 수(유한값, r >= rmin; ROI·rmax 무관)
};

// 자기차체 판정. 차체 + self_tol 안쪽 점 제거. 단 앞범퍼 앞쪽(x > front) 점은 제거하지 않음
// (Run78A collision.drop_self_points 규칙: 범퍼에 붙은 박스 정면이 지워져 빈 공간으로 보였던 run6 사례). 부착물은 self_boxes 로만 제거.
inline bool in_self(const LidarConfig& c, const Footprint& f, Vec2 p) {
  if (p.x >= -f.rear - c.self_tol && p.x <= f.front && std::abs(p.y) <= f.half + c.self_tol) return true;
  for (size_t i = 0; i + 3 < c.self_boxes.size(); i += 4)
    if (p.x >= c.self_boxes[i] && p.x <= c.self_boxes[i + 1] && p.y >= c.self_boxes[i + 2] && p.y <= c.self_boxes[i + 3]) return true;
  return false;
}

// ranges [m]. NaN/inf/범위밖 무시. (run60 r60_scan 과 동일 변환)
inline void convert_scan(const LidarConfig& c, const Footprint& f, const float* ranges, int n, double angle_min,
                         double angle_inc, ScanFrame& out) {
  out.pts.clear(); out.pts.reserve(n); out.n_raw = 0; out.n_self = 0; out.n_beams = n; out.n_valid = 0;
  for (int i = 0; i < n; ++i) {
    double r = ranges[i];
    if (!std::isfinite(r) || r < c.rmin) continue;
    ++out.n_valid;                       // 반사 있음 (먼 벽 포함): 정상 빈 공간과 센서 이상(무반사) 구분용
    if (r > c.rmax) continue;
    double a = angle_min + angle_inc * i; if (c.inverted) a = -a; a += c.angle_offset;
    Vec2 p{c.lx + r * std::cos(a), c.ly + r * std::sin(a)};
    if (p.x < c.roi_x0 || p.x > c.roi_x1 || p.y < c.roi_y0 || p.y > c.roi_y1) continue;
    ++out.n_raw;
    if (in_self(c, f, p)) { ++out.n_self; continue; }
    out.pts.push_back(p);
  }
}
using ScanPtr = std::shared_ptr<const ScanFrame>;
}  // namespace tt02
