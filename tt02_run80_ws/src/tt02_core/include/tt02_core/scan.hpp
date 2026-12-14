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
  double rmin = .05, rmax = 6.0;             // 처리 범위 (rmax 초과 정상 반사는 점으로 쓰지 않되 유효 반사로 계수)
  double sensor_range_max = 6.0;             // LaserScan.range_max 가 무효(<=0, NaN)일 때만 쓰는 센서 측정 상한 (보수적으로 rmax 와 같게)
  double roi_x0 = -.30, roi_x1 = 2.5, roi_y0 = -1.0, roi_y1 = 1.0;
  std::vector<double> self_boxes;            // [x0,x1,y0,y1]*N 차체 밖으로 돌출된 부착물 고정 반사. 실측 전 빈 값 유지 (임의 설정 금지)
};

struct ScanFrame {
  double stamp = kNaN;      // 스캔 시각 (ROS time)
  Pose2 pose;               // 그 시각 odom 자세 (DriveCore 가 PoseHistory 보간으로 결합, 외삽 없음)
  double odo = 0;
  bool pose_ok = false;
  Polyline pts;             // 차량좌표 (stamp 시점)
  int n_raw = 0, n_self = 0;
  int n_beams = 0, n_valid = 0;   // 전체 광선 수, 유효 측정 광선 수 (센서 측정범위 [range_min, range_max] 안; ROI·처리 rmax 무관)
  int n_out = 0;                  // 측정범위 밖 거리값 (무반사 inf 포함, 1000 m 등 비정상값)
  int n_band = 0;                 // 차체 외곽 밖 3 cm 이내 점 수 (진단: 정지 상태에서 계속 나오면 차체 돌출부 반사 의심 -> self_boxes 실측 대상)
  // Valid range before ROI cropping. Zero means unknown, never a free ray.
  Vec2 origin{};
  double first_angle = 0, angle_step = 0;
  std::vector<float> rays;
  double rx = kNaN;               // 노드 수신 시각 (자세 대기시간 상한 판정용, 없으면 stamp)
};

// 자기차체 판정: 실제 차체 외곽(Footprint) 내부 점만 자기 반사로 제거. 외곽 밖 점은 1 cm 라도 장애물 후보로 유지
// (외부 물체는 차체 내부에 있을 수 없음 = 충돌 상태. 차체 여유대는 안전검사가 판정). 차체 밖 돌출 부착물은 실측 self_boxes 로만 제거.
// R2 까지의 self_tol(외곽 + 2 cm) 제거: 측면·후면 2 cm 안 실제 장애물을 지우던 결함.
inline bool in_self(const LidarConfig& c, const Footprint& f, Vec2 p) {
  if (p.x > -f.rear && p.x < f.front && std::abs(p.y) < f.half) return true;
  for (size_t i = 0; i + 3 < c.self_boxes.size(); i += 4)
    if (p.x >= c.self_boxes[i] && p.x <= c.self_boxes[i + 1] && p.y >= c.self_boxes[i + 2] && p.y <= c.self_boxes[i + 3]) return true;
  return false;
}

// ranges [m]. range_min/range_max: LaserScan 의 센서 측정범위 (무효면 c.rmin / c.sensor_range_max).
// 측정범위 안 = 유효 반사 (먼 벽 포함, 처리 rmax 와 무관) / 밖(inf, NaN, 1000 m 등) = 무효. (좌표 변환은 run60 r60_scan 과 동일)
inline void convert_scan(const LidarConfig& c, const Footprint& f, const float* ranges, int n, double angle_min,
                         double angle_inc, ScanFrame& out, double range_min = kNaN, double range_max = kNaN) {
  const double lo = std::max(c.rmin, std::isfinite(range_min) && range_min >= 0 ? range_min : 0.);
  const double hi = std::isfinite(range_max) && range_max > lo ? range_max : c.sensor_range_max;
  out.origin = {c.lx,c.ly};
  out.first_angle = c.angle_offset + (c.inverted ? -angle_min : angle_min);
  out.angle_step = c.inverted ? -angle_inc : angle_inc;
  out.rays.assign(n, 0);
  out.pts.clear(); out.pts.reserve(n); out.n_raw = 0; out.n_self = 0; out.n_beams = n; out.n_valid = 0; out.n_out = 0;
  for (int i = 0; i < n; ++i) {
    double r = ranges[i];
    if (!std::isfinite(r) || r < lo || r > hi) { ++out.n_out; continue; }
    out.rays[i] = r;
    ++out.n_valid;                       // 측정범위 안 반사: 정상 빈 공간(먼 벽)과 센서 이상(무반사·비정상값) 구분용
    if (r > c.rmax) continue;
    double a = angle_min + angle_inc * i; if (c.inverted) a = -a; a += c.angle_offset;
    Vec2 p{c.lx + r * std::cos(a), c.ly + r * std::sin(a)};
    if (p.x < c.roi_x0 || p.x > c.roi_x1 || p.y < c.roi_y0 || p.y > c.roi_y1) continue;
    ++out.n_raw;
    if (in_self(c, f, p)) { ++out.n_self; continue; }
    if (p.x > -f.rear - .03 && p.x < f.front + .03 && std::abs(p.y) < f.half + .03) ++out.n_band;
    out.pts.push_back(p);
  }
}
using ScanPtr = std::shared_ptr<const ScanFrame>;
}  // namespace tt02
