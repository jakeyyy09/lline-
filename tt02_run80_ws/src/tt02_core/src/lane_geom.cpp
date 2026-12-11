// lane_logic.py / turn69.py / steering.py 기하 함수의 C++ 이식 (수치 규칙 동일).
#include <numeric>
#include "tt02_core/lane.hpp"
#include "tt02_core/numeric.hpp"

namespace tt02 {
Polyline lane_resample(const Polyline& poly, double step) {
  if (poly.size() < 2) return poly;
  std::vector<double> s(poly.size(), 0.);
  for (size_t i = 1; i < poly.size(); ++i) s[i] = s[i - 1] + norm(poly[i] - poly[i - 1]);
  if (s.back() < step) return poly;
  std::vector<double> ss = np_arange(0., s.back() + 1e-9, step);
  std::vector<double> xs(poly.size()), ys(poly.size());
  for (size_t i = 0; i < poly.size(); ++i) { xs[i] = poly[i].x; ys[i] = poly[i].y; }
  Polyline out(ss.size());
  for (size_t i = 0; i < ss.size(); ++i) out[i] = {np_interp(ss[i], s, xs), np_interp(ss[i], s, ys)};
  if (out.size() >= 5) {
    Polyline sm = out;
    for (size_t i = 1; i + 1 < out.size(); ++i) sm[i] = (out[i - 1] + out[i] + out[i + 1]) * (1. / 3.);
    out = sm;
  }
  return out;
}

Polyline smooth_path(const Polyline& poly, double step, double half) {
  if (poly.size() < 3) return poly;
  std::vector<double> s(poly.size(), 0.);
  for (size_t i = 1; i < poly.size(); ++i) s[i] = s[i - 1] + norm(poly[i] - poly[i - 1]);
  if (s.back() < 2 * step) return poly;
  Polyline out;
  for (double u = 0; u <= s.back() + 1e-9; u += step) {
    double S[5] = {0, 0, 0, 0, 0}, X[3] = {0, 0, 0}, Y[3] = {0, 0, 0};   // 가중 최소제곱 x(s), y(s) = a + b t + c t^2, t = s - u
    for (size_t i = 0; i < poly.size(); ++i) {
      double t = s[i] - u; if (std::abs(t) > half) continue;
      double w = 1 - (t / half) * (t / half), tp = 1;
      for (int k = 0; k < 5; ++k) { S[k] += w * tp; if (k < 3) { X[k] += w * tp * poly[i].x; Y[k] += w * tp * poly[i].y; } tp *= t; }
    }
    double det = S[0] * (S[2] * S[4] - S[3] * S[3]) - S[1] * (S[1] * S[4] - S[3] * S[2]) + S[2] * (S[1] * S[3] - S[2] * S[2]);
    if (std::abs(det) < 1e-12 || S[0] < 3) continue;   // 창 안 점 부족 (양 끝): 건너뜀
    auto a0 = [&](const double* R) { return (R[0] * (S[2] * S[4] - S[3] * S[3]) - S[1] * (R[1] * S[4] - S[3] * R[2]) + S[2] * (R[1] * S[3] - S[2] * R[2])) / det; };
    out.push_back({a0(X), a0(Y)});
  }
  return out.size() >= 3 ? out : poly;
}

Polyline clean_path_prefix(const Polyline& raw) {
  // r62_prefix 원문
  int n = int(raw.size());
  Polyline p; int end = 0;
  for (; end < n; end++) {
    if (!finite(raw[end])) break;
    if (end && norm(raw[end] - raw[end - 1]) > .095) break;
  }
  if (end < 4) return {};
  for (int i = 0; i < end; i++) if (!i || norm(raw[i] - raw[i - 1]) > 1e-5) p.push_back(raw[i]);
  int m = int(p.size());
  if (m < 4) return {};
  std::vector<double> arc(m, 0.);
  for (int i = 1; i < m; i++) arc[i] = arc[i - 1] + norm(p[i] - p[i - 1]);
  if (arc.back() < .055) return {};
  std::vector<double> ss;
  for (int i = 0; i * .025 < arc.back(); i++) ss.push_back(i * .025);
  ss.push_back(arc.back());
  Polyline z; int k = 0;
  for (double s : ss) {
    while (k + 1 < m - 1 && arc[k + 1] <= s) k++;
    double den = arc[k + 1] - arc[k], f = den > 0 ? (s - arc[k]) / den : 0.;
    z.push_back(p[k] + (p[k + 1] - p[k]) * f);
  }
  double cut = arc.back() + 1;
  for (int i = 3; i + 3 < int(z.size()); i++) {
    Vec2 a = z[i] - z[i - 3], b = z[i + 3] - z[i]; double d = norm(a) * norm(b);
    if (d > 1e-6 && dot(a, b) < -.34 * d) { cut = std::min(cut, ss[i]); break; }
  }
  for (int j = 2; j < m - 1 && arc[j] < cut; j++) {
    bool hit = false;
    for (int i = 0; i + 2 <= j; i++) {
      Vec2 u = p[i + 1] - p[i], v = p[j + 1] - p[j];
      if (cross(u, p[j] - p[i]) * cross(u, p[j + 1] - p[i]) < -1e-14 && cross(v, p[i] - p[j]) * cross(v, p[i + 1] - p[j]) < -1e-14) { cut = arc[j]; hit = true; break; }
    }
    (void)hit;
  }
  for (int j = 6; j < int(z.size()) && ss[j] < cut; j++)
    for (int i = 0; i + 6 <= j; i++)
      if (ss[j] - ss[i] >= .149 && norm(z[i] - z[j]) < .018) { cut = ss[j]; break; }
  Polyline out; int count = 0;
  while (count < m && arc[count] < cut) { out.push_back(p[count]); count++; }
  return out;
}

bool usable_path(const Polyline& p, double min_radius, size_t min_points) {
  return p.size() >= min_points && all_finite(p) && p.back().x > .10 && norm(p.back()) >= min_radius;
}

std::vector<double> path_curvatures(const Polyline& p) {
  std::vector<double> out; int n = int(p.size());
  if (n < 5) return out;
  int k = std::min(3, (n - 1) / 2);
  for (int i = 0; i + 2 * k < n; ++i) {
    Vec2 a = p[i], b = p[i + k], c = p[i + 2 * k], v = b - a, w = c - b;
    double den = norm(v) * norm(w) * norm(c - a);
    out.push_back(2 * (v.x * w.y - v.y * w.x) / std::max(den, 1e-9));
  }
  return out;
}

double heading_change(const Polyline& poly, double min_len) {
  if (poly.size() < 4 || length(poly) < min_len) return 0.;
  int n = int(poly.size()), k = std::max(2, n / 3);
  Vec2 t0 = poly[k] - poly[0], t1 = poly[n - 1] - poly[n - 1 - k];
  double end = std::atan2(t1.y, t1.x);
  double chg = py_mod(end - std::atan2(t0.y, t0.x) + kPi, 2 * kPi) - kPi;
  return std::abs(end) >= std::abs(chg) ? end : chg;
}

double bend69(const Polyline& edge) {
  Polyline p = edge;
  if (p.size() < 8 || !all_finite(p)) return 0.;
  if (p.back().x < p.front().x) std::reverse(p.begin(), p.end());
  std::vector<double> s(p.size(), 0.), xs(p.size()), ys(p.size());
  for (size_t i = 0; i < p.size(); ++i) { if (i) s[i] = s[i - 1] + norm(p[i] - p[i - 1]); xs[i] = p[i].x; ys[i] = p[i].y; }
  if (s.back() < .32 || p[0].x > .90) return 0.;
  std::vector<double> u = np_linspace(.04 * s.back(), .96 * s.back(), 7), h;
  Polyline q; for (double v : u) q.push_back({np_interp(v, s, xs), np_interp(v, s, ys)});
  for (size_t i = 0; i + 1 < q.size(); ++i) { Vec2 v = q[i + 1] - q[i]; if (norm(v) < .025) return 0.; h.push_back(std::atan2(v.y, v.x)); }
  h = np_unwrap(h);
  std::vector<double> dh; for (size_t i = 0; i + 1 < h.size(); ++i) dh.push_back(h[i + 1] - h[i]);
  double a = (h[h.size() - 2] + h[h.size() - 1]) / 2 - (h[0] + h[1]) / 2; int d = a > 0 ? 1 : -1;
  if (std::abs(a) < 16 * kPi / 180 || std::abs(a) > 95 * kPi / 180) return 0.;
  double mx = 0, back = 0; int pos = 0;
  for (double x : dh) { mx = std::max(mx, std::abs(x)); back += std::max(0., -d * x); if (d * x > 2 * kPi / 180) ++pos; }
  if (mx > 42 * kPi / 180 || back > 10 * kPi / 180) return 0.;
  if (pos < 2) return 0.;
  return a;
}

int inside_turn69(const Polyline* left, const Polyline* right) {
  double l = left ? bend69(*left) : 0., r = right ? bend69(*right) : 0.;
  if (l > 0 && r < 0) return 0;
  return l > 0 ? 1 : (r < 0 ? -1 : 0);
}

bool aligned_pair69(const Polyline& left, const Polyline& right) {
  for (const Polyline* e : {&left, &right}) {
    Polyline p = *e;
    if (p.size() < 8 || !all_finite(p)) return false;
    if (p.back().x < p.front().x) std::reverse(p.begin(), p.end());
    std::vector<double> s(p.size(), 0.), xs(p.size()), ys(p.size());
    for (size_t i = 0; i < p.size(); ++i) { if (i) s[i] = s[i - 1] + norm(p[i] - p[i - 1]); xs[i] = p[i].x; ys[i] = p[i].y; }
    if (s.back() < .32 || p[0].x > .90) return false;
    auto u = np_linspace(0, s.back(), 5); Polyline q;
    for (double v : u) q.push_back({np_interp(v, s, xs), np_interp(v, s, ys)});
    for (size_t i = 0; i + 1 < q.size(); ++i) { Vec2 v = q[i + 1] - q[i]; if (norm(v) < .025 || std::abs(std::atan2(v.y, v.x)) > 12 * kPi / 180) return false; }
  }
  return true;
}
}  // namespace tt02
