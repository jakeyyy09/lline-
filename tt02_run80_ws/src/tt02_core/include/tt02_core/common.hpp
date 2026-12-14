// Run80 공통 기하 타입. ROS 비의존. 차량 좌표: 후륜축 원점, x 전방, y 좌측, m/rad.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace tt02 {
constexpr double kPi = 3.14159265358979323846;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

struct Vec2 { double x = 0, y = 0; };
inline Vec2 operator+(Vec2 a, Vec2 b) { return {a.x + b.x, a.y + b.y}; }
inline Vec2 operator-(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }
inline Vec2 operator*(Vec2 a, double s) { return {a.x * s, a.y * s}; }
inline double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
inline double cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
inline double norm(Vec2 a) { return std::hypot(a.x, a.y); }
inline bool finite(Vec2 a) { return std::isfinite(a.x) && std::isfinite(a.y); }

using Polyline = std::vector<Vec2>;

inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double clip(double x, double a, double b) { return std::max(a, std::min(b, x)); }

// SE(2) 자세. world 좌표(odom)에서 차량 원점·방향.
struct Pose2 {
  double x = 0, y = 0, yaw = 0;
  Vec2 to_world(Vec2 p) const {
    double c = std::cos(yaw), s = std::sin(yaw);
    return {x + c * p.x - s * p.y, y + s * p.x + c * p.y};
  }
  Vec2 to_local(Vec2 p) const {
    double c = std::cos(yaw), s = std::sin(yaw), dx = p.x - x, dy = p.y - y;
    return {c * dx + s * dy, -s * dx + c * dy};
  }
  // 이 자세 기준 상대자세 (other 를 이 자세의 지역좌표로)
  Pose2 relative(const Pose2& other) const {
    Vec2 p = to_local({other.x, other.y});
    return {p.x, p.y, wrap(other.yaw - yaw)};
  }
  Pose2 compose(const Pose2& local) const {
    Vec2 p = to_world({local.x, local.y});
    return {p.x, p.y, wrap(yaw + local.yaw)};
  }
};

inline Polyline to_world(const Pose2& pose, const Polyline& local) {
  Polyline out; out.reserve(local.size());
  for (auto& p : local) out.push_back(pose.to_world(p));
  return out;
}
inline Polyline to_local(const Pose2& pose, const Polyline& world) {
  Polyline out; out.reserve(world.size());
  for (auto& p : world) out.push_back(pose.to_local(p));
  return out;
}
inline double length(const Polyline& p) {
  double s = 0; for (size_t i = 1; i < p.size(); ++i) s += norm(p[i] - p[i - 1]); return s;
}
inline bool all_finite(const Polyline& p) {
  for (auto& q : p) { if (!finite(q)) return false; }
  return true;
}
// 호 길이 등간격 재샘플 (평활 없음).
inline Polyline resample(const Polyline& p, double step) {
  if (p.size() < 2) return p;
  std::vector<double> s(p.size(), 0.);
  for (size_t i = 1; i < p.size(); ++i) s[i] = s[i - 1] + norm(p[i] - p[i - 1]);
  if (s.back() < step) return p;
  Polyline out; size_t j = 0;
  for (double u = 0; u <= s.back() + 1e-9; u += step) {
    while (j + 1 < p.size() - 1 && s[j + 1] < u) ++j;
    double d = s[j + 1] - s[j], f = d > 0 ? (u - s[j]) / d : 0.;
    f = clip(f, 0., 1.);
    out.push_back(p[j] + (p[j + 1] - p[j]) * f);
  }
  return out;
}
// 점-선분 최근접 (station, signed lateral(+좌), distance)
struct Projection { double station = 0, lateral = 0, distance = kInf; size_t seg = 0; double heading = 0; };
inline Projection project_impl(const Polyline& p, Vec2 q, bool road) {
  size_t last = p.size();
  if (road) while (last > 1 && norm(p[last-1]-p[last-2]) < 1e-9) --last;
  Projection best; double s0 = 0, best_sq=kInf;
  for (size_t i = 0; i + 1 < p.size(); ++i) {
    Vec2 v = p[i + 1] - p[i]; double L = norm(v);
    if (L < 1e-9) continue;
    double f = dot(q - p[i], v) / (L * L);
    if (!road || s0 > 0) f = std::max(0., f);
    if (!road || i + 2 != last) f = std::min(1., f);
    Vec2 e=q-(p[i]+v*f); double d=dot(e,e);
    if (d < best_sq) {
      best_sq = d; best.station = s0 + f * L; best.seg = i;
      best.lateral = cross(v, q - p[i]) / L;
    }
    s0 += L;
  }
  if (best_sq<kInf) {
    Vec2 t=p[best.seg+1]-p[best.seg];
    best.heading=std::atan2(t.y,t.x);
    best.distance=std::sqrt(best_sq);
  }
  return best;
}
// Finite paths stop at their endpoints. Road station continues along end tangents.
inline Projection project(const Polyline& p, Vec2 q) { return project_impl(p, q, false); }
inline Projection project_road(const Polyline& p, Vec2 q) { return project_impl(p, q, true); }
}  // namespace tt02
