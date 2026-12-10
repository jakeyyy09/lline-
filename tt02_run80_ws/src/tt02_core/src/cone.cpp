#include "tt02_core/cone.hpp"
#include <algorithm>
#include <cmath>
#include <tuple>

namespace tt02 {
namespace {
double median(std::vector<double> v) {
  std::sort(v.begin(), v.end()); size_t n = v.size(); if (!n) return kNaN;
  return n % 2 ? v[n / 2] : .5 * (v[n / 2 - 1] + v[n / 2]);
}
double ptp(const std::vector<double>& v) { auto mm = std::minmax_element(v.begin(), v.end()); return v.empty() ? 0 : *mm.second - *mm.first; }
}  // namespace

std::vector<ConeCluster> cluster_scan(const Polyline& pts, double link, int min_pts) {
  std::vector<ConeCluster> out; if (pts.empty()) return out;
  auto flush = [&](size_t a, size_t b) {
    if (int(b - a) < min_pts) return;
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9, sx = 0, sy = 0;
    for (size_t i = a; i < b; ++i) { x0 = std::min(x0, pts[i].x); x1 = std::max(x1, pts[i].x); y0 = std::min(y0, pts[i].y); y1 = std::max(y1, pts[i].y); sx += pts[i].x; sy += pts[i].y; }
    out.push_back({{sx / (b - a), sy / (b - a)}, std::hypot(x1 - x0, y1 - y0), int(b - a)});
  };
  size_t start = 0;
  for (size_t i = 1; i < pts.size(); ++i) if (std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y) > link) { flush(start, i); start = i; }
  flush(start, pts.size());
  if (out.size() > 1) {   // 360° 처음/끝 연결 물체
    const ConeCluster a = out.front(), b = out.back();
    if (std::hypot(a.c.x - b.c.x, a.c.y - b.c.y) < link && std::hypot(pts.front().x - pts.back().x, pts.front().y - pts.back().y) < link) {
      int n = a.n + b.n; out.front() = {{(a.c.x * a.n + b.c.x * b.n) / n, (a.c.y * a.n + b.c.y * b.n) / n}, std::max(a.w, b.w) + link, n}; out.pop_back();
    }
  }
  return out;
}

void ConeTracker::update(const std::vector<ConeCluster>& clusters, const Pose2& sp, const std::vector<Vec2>& auth_world,
                         const Pose2& now_pose, double rear) {
  std::vector<int> cand;
  for (int i = 0; i < int(clusters.size()); ++i) if (clusters[i].w >= cfg.w_min && clusters[i].w <= cfg.w_max && clusters[i].n >= cfg.min_pts) cand.push_back(i);
  // 카메라 승인: 한 카메라 콘은 가까운 군집 하나만 승인 (정규화 거리 오름차순 1:1)
  std::vector<std::tuple<double, int, int>> edges;
  for (int j = 0; j < int(auth_world.size()); ++j) {
    Vec2 q = sp.to_local(auth_world[j]);
    for (int i : cand) { double dx = std::abs(clusters[i].c.x - q.x), dy = std::abs(clusters[i].c.y - q.y);
      if (dx <= cfg.auth_dx && dy <= cfg.auth_dy) edges.emplace_back(std::hypot(dx / cfg.auth_dx, dy / cfg.auth_dy), j, i); }
  }
  std::sort(edges.begin(), edges.end());
  std::vector<char> used_det(auth_world.size(), 0), approved(clusters.size(), 0);
  for (auto& [d, j, i] : edges) if (!used_det[j] && !approved[i]) { used_det[j] = 1; approved[i] = 1; }
  for (auto& t : tracks_) ++t.miss;
  std::vector<char> used(tracks_.size(), 0);
  for (int i : cand) {
    Vec2 w = sp.to_world(clusters[i].c); int best = -1; double bd = cfg.gate;
    for (int k = 0; k < int(tracks_.size()); ++k) { double d = std::hypot(tracks_[k].w.x - w.x, tracks_[k].w.y - w.y); if (!used[k] && d < bd) { best = k; bd = d; } }
    if (best < 0) { if (!approved[i]) continue; tracks_.push_back({w, 1, 0}); used.push_back(1); }
    else { Track& t = tracks_[best]; t.w = {.5 * (t.w.x + w.x), .5 * (t.w.y + w.y)}; ++t.hits; t.miss = 0; used[best] = 1; }
  }
  std::vector<Track> keep;
  for (auto& t : tracks_) {
    bool ok = t.hits >= cfg.confirm; if (ok) seen_ = true;
    if (now_pose.to_local(t.w).x < -(rear + .05)) { if (ok) ++passed_; continue; }   // 뒤범퍼 뒤로 통과
    if (t.miss > cfg.max_miss) continue;                                             // 앞에서 소실: 통과로 세지 않음
    keep.push_back(t);
  }
  tracks_.swap(keep);
}

Polyline ConeTracker::confirmed_local(const Pose2& now_pose, double x_min, double x_max) const {
  Polyline out;
  for (auto& t : tracks_) if (t.hits >= cfg.confirm) { Vec2 q = now_pose.to_local(t.w); if (q.x > x_min && q.x <= x_max) out.push_back(q); }
  return out;
}

std::optional<ConeGeometry> cone_geometry(const Polyline& cones, bool interior, const ConeGeometry* prior) {
  Polyline p;
  for (auto& c : cones) if (std::isfinite(c.x) && std::isfinite(c.y) && c.x > (interior ? -.16 : .15) && c.x < 2.3) p.push_back(c);
  if (p.size() < 2) return std::nullopt;
  std::sort(p.begin(), p.end(), [](const Vec2& a, const Vec2& b) { return a.x < b.x; });
  if (p.size() > 24) p.resize(24);
  const size_t N = p.size(); const double deg = kPi / 180;
  bool have = false; double bscore = 0; ConeGeometry best;
  for (int hd = -50; hd <= 50; hd += 5) {
    double h = hd * deg, ux = std::cos(h), uy = std::sin(h);
    std::vector<double> x(N), y(N); for (size_t i = 0; i < N; ++i) { x[i] = p[i].x * ux + p[i].y * uy; y[i] = -p[i].x * uy + p[i].y * ux; }
    std::vector<double> sy = y; std::sort(sy.begin(), sy.end());
    for (size_t c = 0; c + 1 < N; ++c) {
      if (sy[c + 1] - sy[c] < .20) continue;
      double cut = .5 * (sy[c] + sy[c + 1]);
      std::vector<double> ya, yb; for (size_t i = 0; i < N; ++i) (y[i] < cut ? ya : yb).push_back(y[i]);
      if (ya.size() < 2 || yb.size() < 2) continue;
      double lo = median(ya), hi = median(yb); if (hi - lo < .32 || hi - lo > 1.20) continue;
      std::vector<int> A, B; for (size_t i = 0; i < N; ++i) { if (std::abs(y[i] - lo) < .095) A.push_back(int(i)); if (std::abs(y[i] - hi) < .095) B.push_back(int(i)); }
      if (A.size() < 2 || B.size() < 2) continue;
      std::vector<double> xa, xb, yA, yB; for (int i : A) { xa.push_back(x[i]); yA.push_back(y[i]); } for (int i : B) { xb.push_back(x[i]); yB.push_back(y[i]); }
      if (ptp(xa) < .18 || ptp(xb) < .18) continue;
      double xa0 = *std::min_element(xa.begin(), xa.end()), xa1 = *std::max_element(xa.begin(), xa.end());
      double xb0 = *std::min_element(xb.begin(), xb.end()), xb1 = *std::max_element(xb.begin(), xb.end());
      if (std::min(xa1, xb1) - std::max(xa0, xb0) < .08) continue;
      if (xa0 > 1.5 || xb0 > 1.5) continue;
      lo = median(yA); hi = median(yB); double mid = .5 * (lo + hi), width = hi - lo;
      if (width < .32 || width > 1.2) continue;
      double ea = 0, eb = 0; for (double v : yA) ea += std::abs(v - lo); for (double v : yB) eb += std::abs(v - hi);
      double score = double(A.size() + B.size()) - 12 * (ea / A.size() + eb / B.size()) - .5 * std::abs(h);
      if (prior) score -= 2 * std::abs(mid - prior->mid) + std::abs(h - prior->heading);
      if (have && score <= bscore) continue;
      // 두 줄 공통 접선 (각 줄 중심 제거 후 주성분)
      auto centered = [&](const std::vector<int>& S, double& sxx, double& sxy, double& syy) {
        double mx = 0, my = 0; for (int i : S) { mx += p[i].x; my += p[i].y; } mx /= S.size(); my /= S.size();
        for (int i : S) { double a = p[i].x - mx, b = p[i].y - my; sxx += a * a; sxy += a * b; syy += b * b; } };
      double sxx = 0, sxy = 0, syy = 0; centered(A, sxx, sxy, syy); centered(B, sxx, sxy, syy);
      double hh = .5 * std::atan2(2 * sxy, sxx - syy);   // 최대 고유값 방향 (vx >= 0)
      ConeGeometry g{h, mid, width, false};
      if (std::abs(hh - h) <= 7 * deg) {
        double nx = -std::sin(hh), ny = std::cos(hh); std::vector<double> la, lb;
        for (int i : A) la.push_back(p[i].x * nx + p[i].y * ny);
        for (int i : B) lb.push_back(p[i].x * nx + p[i].y * ny);
        double low = median(la), high = median(lb);
        if (high - low >= .32 && high - low <= 1.2) g = {hh, .5 * (low + high), high - low, false};
      }
      have = true; bscore = score; best = g;
    }
  }
  if (!have && interior && prior) {   // 한 줄만: 실제 두 줄에서 얻은 직전 폭으로만 중앙 보정
    double h = prior->heading, ux = std::cos(h), uy = std::sin(h);
    for (int side : {-1, 1}) {
      double expected = prior->mid + side * prior->width / 2; std::vector<double> ys, xs;
      for (auto& q : p) { double yy = -q.x * uy + q.y * ux; if (std::abs(yy - expected) < .10) { ys.push_back(yy); xs.push_back(q.x * ux + q.y * uy); } }
      if (ys.size() >= 3 && ptp(xs) >= .20 && (!have || double(ys.size()) > bscore)) {
        have = true; bscore = double(ys.size()); best = {h, median(ys) - side * prior->width / 2, prior->width, true};
      }
    }
  }
  if (!have) return std::nullopt;
  return best;
}
}  // namespace tt02
