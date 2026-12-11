#include "tt02_core/fork.hpp"
#include <algorithm>
#include <cmath>
#include <optional>

namespace tt02 {
namespace {
struct LineFit { Vec2 t, n; double off = 0, span = 0; };
// road45._fit (TLS, 직교 잔차)
std::optional<LineFit> fit(const Polyline& in) {
  Polyline p; for (auto& q : in) if (std::isfinite(q.x) && std::isfinite(q.y) && q.x > .05) p.push_back(q);
  if (p.size() < 7) return std::nullopt;
  double xmin = kInf, xmax = -kInf; for (auto& q : p) { xmin = std::min(xmin, q.x); xmax = std::max(xmax, q.x); }
  if (xmin > .85 || xmax - xmin < .27) return std::nullopt;
  Vec2 m{0, 0}; for (auto& q : p) m = m + q; m = m * (1. / p.size());
  double sxx = 0, sxy = 0, syy = 0; for (auto& q : p) { Vec2 d = q - m; sxx += d.x * d.x; sxy += d.x * d.y; syy += d.y * d.y; }
  double th = .5 * std::atan2(2 * sxy, sxx - syy); Vec2 t{std::cos(th), std::sin(th)};
  if (t.x < 0) t = t * -1.;
  if (t.x < std::cos(50 * kPi / 180)) return std::nullopt;
  Vec2 n{-t.y, t.x}; double off = dot(m, n);
  std::vector<double> err; double smin = kInf, smax = -kInf;
  for (auto& q : p) { err.push_back(std::abs(dot(q, n) - off)); double s = dot(q, t); smin = std::min(smin, s); smax = std::max(smax, s); }
  std::vector<double> e = err; std::sort(e.begin(), e.end());
  double q85 = e[std::min(e.size() - 1, size_t(.85 * (e.size() - 1) + .5))];
  if (q85 > .028 || e.back() > .065 || smax - smin < .32 || xmax < .65) return std::nullopt;
  return LineFit{t, n, off, smax - smin};
}
bool parallel(const LineFit& a, const LineFit& b) { return dot(a.t, b.t) >= std::cos(9 * kPi / 180); }
}  // namespace

bool dash_pair(const std::vector<ObservedLine>& lines, double width) {
  std::vector<LineFit> ds;
  for (auto& l : lines) if (l.kind == 'D') if (auto f = fit(l.xy)) {
    bool dup = false; for (auto& g : ds) if (parallel(*f, g) && std::abs(f->off - g.off) < .065) dup = true;   // 같은 선 중복 제거
    if (!dup) ds.push_back(*f);
  }
  for (size_t i = 0; i < ds.size(); ++i) for (size_t j = i + 1; j < ds.size(); ++j)
    if (parallel(ds[i], ds[j]) && std::abs(std::abs(ds[i].off - ds[j].off) - width) < .09) return true;
  return false;
}

bool apex_between_dash_pair(const std::vector<ObservedLine>& lines, double width, double fork_x, bool* tip_seen) {
  if (tip_seen) *tip_seen = false;
  if (!std::isfinite(fork_x)) return false;
  std::vector<LineFit> ds;
  for (auto& l : lines) if (l.kind == 'D') if (auto f = fit(l.xy)) {
    bool dup = false; for (auto& g : ds) if (parallel(*f, g) && std::abs(f->off - g.off) < .065) dup = true;
    if (!dup) ds.push_back(*f);
  }
  for (auto& l : lines) {
    if (l.kind != 'Y' || l.xy.empty()) continue;
    const Vec2* tip = nullptr; for (auto& q : l.xy) if (std::isfinite(q.x) && std::isfinite(q.y) && (!tip || q.x < tip->x)) tip = &q;
    if (!tip || std::abs(tip->x - fork_x) > .10) continue;
    if (tip_seen) *tip_seen = true;
    for (size_t i = 0; i < ds.size(); ++i) for (size_t j = i + 1; j < ds.size(); ++j) {
      if (!parallel(ds[i], ds[j]) || std::abs(std::abs(ds[i].off - ds[j].off) - width) >= .09) continue;
      double ei = dot(*tip, ds[i].n) - ds[i].off, ej = dot(*tip, ds[j].n) - ds[j].off;
      if (ei * ej < 0 && std::abs(ei) >= .05 && std::abs(ej) >= .05) return true;
    }
  }
  return false;
}

bool obstacle_scene(const std::vector<Detection>& dets, double now, double max_age) {
  std::vector<Vec2> boxes;
  for (auto& d : dets) {
    if (d.cls != "obstacle" || !std::isfinite(d.x) || !std::isfinite(d.y) || !std::isfinite(d.conf)) continue;
    if (now - d.t < 0 || now - d.t > max_age || d.conf < .65 || d.x <= .31 || d.x > 2.8 || std::abs(d.y) > 1.45) continue;
    bool far = true; for (auto& b : boxes) if (std::hypot(d.x - b.x, d.y - b.y) <= .16) far = false;
    if (far) boxes.push_back({d.x, d.y});
  }
  if (boxes.size() >= 2) return true;
  for (auto& b : boxes) if (b.x < 1.25 && std::abs(b.y) < .65) return true;
  return false;
}

ObstacleMatch obstacle_match(const Polyline& pts, const std::vector<Detection>& dets, double link, double obstacle_conf, double sign_conf) {
  ObstacleMatch r; if (pts.empty()) return r;
  std::vector<std::vector<int>> ids{{0}};
  for (int i = 1; i < int(pts.size()); ++i) { if (norm(pts[i] - pts[i - 1]) > link) ids.push_back({}); ids.back().push_back(i); }
  if (ids.size() > 1 && norm(pts.front() - pts.back()) <= link) { ids.back().insert(ids.back().end(), ids[0].begin(), ids[0].end()); ids.erase(ids.begin()); }
  std::vector<Vec2> ctr; for (auto& g : ids) { Vec2 c{0, 0}; for (int i : g) c = c + pts[i]; ctr.push_back(c * (1. / g.size())); }
  std::vector<std::vector<std::string>> tags(ids.size());
  static const std::vector<std::string> kSigns{"A_way", "B_way", "parking", "traffic_red", "traffic_yellow", "traffic_green", "traffic_red_yellow", "no_speed_limit", "slow_down"};
  for (auto& d : dets) {
    const bool obs = d.cls == "obstacle", sign = has_cls(kSigns, d.cls);
    if ((!obs && !sign) || !std::isfinite(d.x) || !std::isfinite(d.y) || !std::isfinite(d.conf) || d.conf < (obs ? obstacle_conf : sign_conf)) continue;
    std::vector<std::pair<double, int>> cand;
    for (int j = 0; j < int(ids.size()); ++j) {
      double dx = std::abs(ctr[j].x - d.x), dy = std::abs(ctr[j].y - d.y);
      if (dx <= .45 && dy <= .35 && ids[j].size() >= 2) cand.push_back({std::hypot(dx / .45, dy / .35), j});
    }
    if (cand.empty()) continue;
    std::sort(cand.begin(), cand.end());
    if (cand.size() > 1 && cand[1].first - cand[0].first < .18) { for (auto& c : cand) tags[c.second].push_back("ambiguous"); }
    else tags[cand[0].second].push_back(obs ? "obstacle" : "sign");
  }
  r.clusters = int(ids.size());
  for (size_t j = 0; j < ids.size(); ++j) {
    bool only = !tags[j].empty(); for (auto& t : tags[j]) if (t != "obstacle") only = false;
    if (only) { ++r.matched; r.centers.push_back(ctr[j]); for (int i : ids[j]) r.points.push_back(pts[i]); }
  }
  return r;
}
}  // namespace tt02
