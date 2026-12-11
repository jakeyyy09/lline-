#include "tt02_core/g2_join.hpp"
#include <algorithm>
#include <array>
#include "tt02_core/lane.hpp"
#include "tt02_core/tracking.hpp"
#include "tt02_core/vehicle.hpp"

namespace tt02 {
bool path_jet(const Polyline& p, int i, Vec2& t, double& k) {
  int n = int(p.size());
  if (i < 1 || i + 1 >= n) return false;
  Vec2 u = p[i] - p[i - 1], v = p[i + 1] - p[i], w = p[i + 1] - p[i - 1];
  double a = norm(u), b = norm(v), c = norm(w);
  if (std::min({a, b, c}) < .005) return false;
  t = {b * u.x / a + a * v.x / b, b * u.y / a + a * v.y / b};
  double l = norm(t); if (l < 1e-8) return false;
  t = {t.x / l, t.y / l};
  k = 2 * cross(u, v) / (a * b * c);
  return std::isfinite(k);
}

bool hermite_bridge(const Polyline& a, int i, const Polyline& b, int j, double speed, double rate, double scale, Polyline& out, double max_len) {
  Vec2 u, v; double k0, k1;
  if (!path_jet(a, i, u, k0) || !path_jet(b, j, v, k1)) return false;
  Vec2 p = a[i], q = b[j], d = q - p; double L = norm(d);
  if (L < .12 || L > max_len || d.x < .08 || dot(u, v) < -.15 || dot(u, d) < .35 * L || dot(v, d) < .35 * L) return false;
  if (k0 < kKMin || k0 > kKMax || k1 < kKMin || k1 > kKMax) return false;
  const double m = L * scale; std::array<Vec2, 6> c{};
  for (int z = 0; z < 2; ++z) {
    auto g = [z](Vec2 x) { return z ? x.y : x.x; };
    double nu = z ? u.x : -u.y, nv = z ? v.x : -v.y;   // 단위 법선 성분
    double A = g(p), B = m * g(u), C = .5 * m * m * k0 * nu;
    double D = g(q) - A - B - C, E = m * g(v) - B - 2 * C, F = m * m * k1 * nv - 2 * C;
    double cz[6] = {A, B, C, 10 * D - 4 * E + .5 * F, -15 * D + 7 * E - F, 6 * D - 3 * E + .5 * F};
    for (int r = 0; r < 6; ++r) (z ? c[r].y : c[r].x) = cz[r];
  }
  const int N = std::max(8, int(std::ceil(L / .018)) + 1);
  out.assign(N, {});
  double prevk = 0; Vec2 prev{};
  for (int h = 0; h <= 4 * (N - 1); ++h) {   // 해석 곡률·곡률 변화율 조밀 검사 후 출력 샘플
    double t = double(h) / (4 * (N - 1)); Vec2 x{}, dx{}, ddx{};
    for (int r = 5; r >= 0; --r) { x.x = x.x * t + c[r].x; x.y = x.y * t + c[r].y; }
    for (int r = 5; r >= 1; --r) { dx.x = dx.x * t + r * c[r].x; dx.y = dx.y * t + r * c[r].y; }
    for (int r = 5; r >= 2; --r) { ddx.x = ddx.x * t + r * (r - 1) * c[r].x; ddx.y = ddx.y * t + r * (r - 1) * c[r].y; }
    double n = norm(dx); if (n < .05 || dx.x < .015) return false;
    double k = cross(dx, ddx) / (n * n * n);
    if (!std::isfinite(k) || k < kKMin || k > kKMax) return false;
    if (h) { double ds = norm(x - prev); if (ds < 1e-7 || std::abs(k - prevk) * std::max(.10, speed) / ds > rate) return false; }
    prev = x; prevk = k;
    if (h % 4 == 0) out[h / 4] = x;
  }
  out.front() = p; out.back() = q;   // 끝점 정확 일치 (부동소수 오차 제거)
  return true;
}

namespace {
// x 단조 정렬 (역행 > .025 거부, 중복 x 제거) (corridor65.ordered)
Polyline ordered(const Polyline& p) {
  if (p.size() < 5 || !all_finite(p)) return {};
  Polyline a = p; if (a.back().x < a.front().x) std::reverse(a.begin(), a.end());
  for (size_t i = 1; i < a.size(); ++i) if (a[i].x - a[i - 1].x < -.025) return {};
  Polyline o; double mx = -1e18;
  for (auto& q : a) { if (o.empty() || std::max(mx, q.x) - mx > .003) o.push_back(q); mx = std::max(mx, q.x); }
  return o;
}
double interp_y(const Polyline& p, double x) {   // x 오름차순 가정, 구간 밖은 끝값
  if (x <= p.front().x) return p.front().y;
  if (x >= p.back().x) return p.back().y;
  auto it = std::lower_bound(p.begin(), p.end(), x, [](const Vec2& a, double v) { return a.x < v; });
  const Vec2& r = *it; const Vec2& l = *(it - 1);
  return l.y + (x - l.x) / std::max(r.x - l.x, 1e-12) * (r.y - l.y);
}
double seg_dist(const Vec2& q, const Polyline& p) {   // 점-폴리라인 최단거리 (구간 투영)
  double best = kInf;
  for (size_t i = 1; i < p.size(); ++i) {
    Vec2 d = p[i] - p[i - 1]; double a = dot(d, d);
    double t = a > 1e-12 ? clip(dot(q - p[i - 1], d) / a, 0., 1.) : 0.;
    best = std::min(best, norm(q - (p[i - 1] + d * t)));
  }
  return best;
}
Polyline dedup(const Polyline& p) {   // 0.006 m 이하 간격 제거 (_array)
  Polyline o; for (auto& q : p) if (o.empty() || norm(q - o.back()) > .006) o.push_back(q);
  return o;
}
}  // namespace

bool inside_edges(const Polyline& path, const Polyline* left, const Polyline* right, double margin) {
  for (int s = 0; s < 2; ++s) {
    const Polyline* e = s ? right : left; double side = s ? -1 : 1; Overlap o;
    if (!e || !path_overlap(*e, path, o)) continue;
    for (size_t i = 0; i < o.x.size(); ++i) if (side * (o.ya[i] - o.yb[i]) < margin) return false;
  }
  return true;
}

bool path_overlap(const Polyline& pa, const Polyline& pb, Overlap& o, double x_lo, double x_hi) {
  Polyline a = ordered(pa), b = ordered(pb);
  if (a.size() < 5 || b.size() < 5) return false;
  double lo = std::max({a.front().x, b.front().x, x_lo}), hi = std::min({a.back().x, b.back().x, x_hi});
  if (hi - lo < .12) return false;
  int n = std::max(8, int((hi - lo) / .025) + 1);
  o.x.resize(n); o.ya.resize(n); o.yb.resize(n);
  for (int i = 0; i < n; ++i) { double x = lo + (hi - lo) * i / (n - 1); o.x[i] = x; o.ya[i] = interp_y(a, x); o.yb[i] = interp_y(b, x); }
  return true;
}

std::vector<Polyline> g2_candidates(const Polyline& a0, const Polyline& b0, double speed, double rate,
                                    const Polyline* left, const Polyline* right, int limit) {
  std::vector<Polyline> res;
  if (!std::isfinite(speed) || rate <= 0 || !all_finite(a0) || !all_finite(b0)) return res;
  Polyline a = dedup(a0), b = dedup(b0);
  if (a.size() < 6 || b.size() < 6) return res;
  // 연결점은 실제 기존·새 경로 위의 점 (임의 끝점 생성 안 함). 탐색 수 제한, 안쪽 앞부분 유지 선호
  std::vector<int> ia, jb;
  for (int i = 1; i + 1 < int(a.size()); ++i) if (a[i].x >= .06 && a[i].x <= .40) ia.push_back(i);
  for (int j = 1; j + 2 < int(b.size()); ++j) if (b[j].x >= .26 && b[j].x <= 1.15) jb.push_back(j);
  if (ia.empty() || jb.empty()) return res;
  auto pick = [](const std::vector<int>& v, std::initializer_list<double> fs) {
    std::vector<int> o; for (double f : fs) o.push_back(v[std::min(v.size() - 1, size_t(f * (v.size() - 1)))]);
    std::sort(o.begin(), o.end()); o.erase(std::unique(o.begin(), o.end()), o.end()); return o; };
  ia = pick(ia, {0., .35, .70, 1.}); jb = pick(jb, {0., .25, .5, .75, 1.});
  const bool edges = (left && left->size() >= 5) || (right && right->size() >= 5);
  std::vector<std::pair<double, Polyline>> found;
  for (int i : ia) for (int j : jb) for (double scale : {1., 1.15, .85}) {
    Polyline mid;
    if (!hermite_bridge(a, i, b, j, std::max(.10, speed), rate, scale, mid)) continue;
    Polyline p(a.begin(), a.begin() + i); p.insert(p.end(), mid.begin(), mid.end()); p.insert(p.end(), b.begin() + j + 1, b.end());
    if (!usable_path(p, .50, 8)) continue;
    bool back = false; for (size_t q = 1; q < p.size(); ++q) if (p[q].x - p[q - 1].x < -.025) back = true;
    if (back) continue;
    // 관측되지 않은 지름길 금지: 연결 구간은 기존·새 경로 중 가까운 쪽에서 .12 m 이내
    double dev = 0, db_sum = 0;
    for (auto& q : mid) { double da = seg_dist(q, a), db = seg_dist(q, b); dev = std::max(dev, std::min(da, db)); db_sum += db; }
    if (dev > .12) continue;
    if (edges) {   // 관측 경계가 없거나 겹치지 않으면 도로 증거가 아님
      Overlap o; bool any = false;
      for (const Polyline* e : {left, right}) if (e && e->size() >= 5 && path_overlap(mid, *e, o)) any = true;
      if (!any || !inside_edges(p, left, right)) continue;
    }
    Reference g; if (!g.build(p)) continue;   // 연결부·새 경로 뒷부분을 포함한 전체 곡률 검사
    double kmax = 0, rmax = 0; bool bad = false;
    for (size_t q = 0; q < g.k.size(); ++q) {
      if (g.k[q] < kKMin || g.k[q] > kKMax) bad = true;
      kmax = std::max(kmax, std::abs(g.k[q]));
      if (q) rmax = std::max(rmax, std::abs(g.k[q] - g.k[q - 1]) / std::max(g.mid[q] - g.mid[q - 1], 1e-9));
    }
    if (bad || rmax * std::max(.10, speed) > rate + .25) continue;
    found.push_back({dev + .06 * db_sum / mid.size() + .015 * kmax, std::move(p)});
  }
  std::stable_sort(found.begin(), found.end(), [](auto& x, auto& y) { return x.first < y.first; });
  for (int q = 0; q < int(found.size()) && q < limit; ++q) res.push_back(std::move(found[q].second));
  return res;
}
}  // namespace tt02
