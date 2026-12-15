// (R4.1) 경계 증거 지도 + 주행 가능 격자 + 차로 슬롯. 설계와 가정은 road_model.hpp, docs/results/R4_1_road_model.md
#include "tt02_core/road_model.hpp"
#include <chrono>
#include <deque>
#include "tt02_core/lane.hpp"
#include "tt02_core/mission_api.hpp"

namespace tt02 {
// (R4.0d) 같은 흰 점선이 인식에서 한 선/여러 조각으로 달리 나뉘어도 같은 선이 되도록 조각 연결.
//   연결: 앞 조각 끝 -> 다음 조각 시작 간격 .5 m 이내, 두 조각 방향과 간격 방향이 모두 .35 rad 이내 [가정]
//   (횡 이격 .5·sin .35 = .17 m < 차로 반폭: 이웃 평행 점선은 연결되지 않음)
std::vector<ObservedLine> join_dashes(std::vector<ObservedLine> obs) {
  auto dir = [](const Polyline& l, bool head) {
    const size_t n = l.size();
    Vec2 d = head ? l[std::min<size_t>(n - 1, 3)] - l[0] : l[n - 1] - l[n > 4 ? n - 4 : 0];
    return std::atan2(d.y, d.x);
  };
  for (bool joined = true; joined;) {
    joined = false;
    for (size_t i = 0; i < obs.size() && !joined; ++i)
      for (size_t j = 0; j < obs.size() && !joined; ++j) {
        if (i == j || obs[i].kind != 'D' || obs[j].kind != 'D' || obs[i].xy.size() < 2 || obs[j].xy.size() < 2) continue;
        const Vec2 g = obs[j].xy.front() - obs[i].xy.back();
        const double gap = norm(g), ai = dir(obs[i].xy, false), aj = dir(obs[j].xy, true);
        const double ag = gap > 1e-3 ? std::atan2(g.y, g.x) : ai;
        if (gap > .50 || std::abs(wrap(ai - aj)) > .35 || std::abs(wrap(ag - ai)) > .35 || std::abs(wrap(ag - aj)) > .35)
          continue;
        obs[i].xy.insert(obs[i].xy.end(), obs[j].xy.begin(), obs[j].xy.end());
        obs.erase(obs.begin() + j);
        joined = true;
      }
  }
  return obs;
}

namespace {
Vec2 left_normal(Vec2 t) {
  const double L = norm(t);
  return L > 1e-9 ? Vec2{-t.y / L, t.x / L} : Vec2{0, 0};
}
std::vector<Vec2> vertex_normals(const Polyline& p) {
  std::vector<Vec2> n(p.size());
  for (size_t i = 0; i < p.size(); ++i) {
    const size_t a = i ? i - 1 : 0, b = std::min(i + 1, p.size() - 1);
    n[i] = left_normal(p[b] - p[a]);
  }
  return n;
}
struct Bounds {
  double x0 = kInf, x1 = -kInf, y0 = kInf, y1 = -kInf;
  void add(Vec2 q, double m = 0) {
    x0 = std::min(x0, q.x - m); x1 = std::max(x1, q.x + m);
    y0 = std::min(y0, q.y - m); y1 = std::max(y1, q.y + m);
  }
  bool overlaps(const Bounds& o) const { return x0 <= o.x1 && o.x0 <= x1 && y0 <= o.y1 && o.y0 <= y1; }
};
Bounds bounds(const Polyline& p, double m = 0) {
  Bounds b;
  for (auto q : p) b.add(q, m);
  return b;
}
// Segment against an axis-aligned box in body coordinates (Liang-Barsky).
bool seg_box(Vec2 a, Vec2 b, double x0, double x1, double y0, double y1) {
  if (x0 > x1 || y0 > y1) return false;
  double lo = 0, hi = 1;
  auto axis = [&](double p, double d, double l, double h) {
    if (std::abs(d) < 1e-12) return p >= l && p <= h;
    double u = (l - p) / d, v = (h - p) / d;
    lo = std::max(lo, std::min(u, v));
    hi = std::min(hi, std::max(u, v));
    return lo <= hi;
  };
  return axis(a.x, b.x - a.x, x0, x1) && axis(a.y, b.y - a.y, y0, y1);
}
// Measured vertices kept; points added only inside gaps longer than step.
Polyline densify(const Polyline& p, double step) {
  Polyline out;
  for (size_t i = 0; i < p.size(); ++i) {
    if (i) {
      const int n = int(std::ceil(norm(p[i] - p[i - 1]) / step));
      for (int k = 1; k < n; ++k) out.push_back(p[i - 1] + (p[i] - p[i - 1]) * (double(k) / n));
    }
    out.push_back(p[i]);
  }
  return out;
}
bool proper_cross(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
  const double d1 = cross(b - a, c - a), d2 = cross(b - a, d - a), d3 = cross(d - c, a - c), d4 = cross(d - c, b - c);
  return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}
}  // namespace

double BoundaryMap::sigma_at(const Point& p, const Pose2& now, double odo, const BoundaryConfig& c) {
  return p.sigma + c.per_m * std::abs(odo - p.odo) +
         c.per_rad * std::abs(wrap(now.yaw - p.yaw)) * norm(p.w - Vec2{now.x, now.y});
}

void BoundaryMap::update(const LaneFrame& f, const BoundaryConfig& c) {
  reg_pairs = 0; reg_dx = reg_dy = reg_th = 0; reg_used = false;
  if (!f.pose_ok || !(f.stamp > last_stamp_)) return;
  if (f.stamp - last_stamp_ > .25) pending_yellow_.clear();
  last_stamp_ = f.stamp;
  std::vector<ObservedLine> obs = f.observed;
  if (obs.empty()) {  // 관측선 목록이 없는 인식 출력: 자차 경계만 (색 미상은 넘을 수 없는 선으로 취급, 보수적)
    if (f.has_left) obs.push_back({f.left_yellow == 0 ? 'D' : 'Y', f.left});
    if (f.has_right) obs.push_back({f.right_yellow == 0 ? 'D' : 'Y', f.right});
  }
  obs = join_dashes(std::move(obs));
  struct New { char kind; Polyline w; double L; Bounds b; };
  std::vector<New> nw;
  for (auto& o : obs)
    if (o.xy.size() >= 2 && all_finite(o.xy) && length(o.xy) > .04) {
      Polyline w = densify(to_world(f.pose, o.xy), .02);  // 점별 관측 기록 (꼭짓점만 있는 입력도 같은 밀도)
      nw.push_back({o.kind, w, length(w), bounds(w, .10)});
    }
  const Pose2& P = f.pose;
  auto prune = [&] {
    for (auto& t : tracks_)
      t.pts.erase(std::remove_if(t.pts.begin(), t.pts.end(), [&](const Point& p) {
        return f.stamp - p.t > c.max_age || sigma_at(p, P, f.odo, c) > c.sigma_max || P.to_local(p.w).x < -1.0;
      }), t.pts.end());
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [](const Track& t) { return t.pts.size() < 2; }),
                  tracks_.end());
  };
  prune();
  // Overlap of a remembered track with a new line: interior projections only.
  struct Hit { size_t k; double lat; Vec2 foot, n; };
  auto overlap = [&](const Track& t, const New& n, std::vector<Hit>* hits) {
    std::vector<double> lat;
    for (size_t k = 0; k < t.pts.size(); ++k) {
      const Vec2 w = t.pts[k].w;
      if (w.x < n.b.x0 || w.x > n.b.x1 || w.y < n.b.y0 || w.y > n.b.y1) continue;
      const auto q = project_road(n.w, w);
      if (q.station < 0 || q.station > n.L) continue;
      lat.push_back(std::abs(q.lateral));
      if (hits) {
        const Vec2 nn{-std::sin(q.heading), std::cos(q.heading)};
        hits->push_back({k, q.lateral, w - nn * q.lateral, nn});
      }
    }
    if (lat.size() < 3) return kInf;
    std::nth_element(lat.begin(), lat.begin() + lat.size() / 2, lat.end());
    return lat[lat.size() / 2];
  };
  // A single colour flip must not turn a tracked crossable divider into
  // a new exterior wall. New non-overlapping yellow remains immediate.
  // The conflicting observation is not used to refresh the old divider.
  std::vector<Track> next_pending;
  nw.erase(std::remove_if(nw.begin(), nw.end(), [&](const New& n) {
    if (n.kind != 'Y') return false;
    bool matches_dash = false, matches_yellow = false;
    for (const auto& tr : tracks_) {
      if (overlap(tr, n, nullptr) > c.match) continue;
      if (tr.kind == 'D') matches_dash = true;
      if (tr.kind == 'Y') matches_yellow = true;
    }
    if (!matches_dash || matches_yellow) return false;
    bool confirmed = false;
    for (const auto& tr : pending_yellow_)
      if (overlap(tr, n, nullptr) <= c.match) confirmed = true;
    Track pending;
    pending.kind = 'Y';
    for (auto q : n.w) pending.pts.push_back({q, f.stamp, f.odo, P.yaw, c.sigma0});
    next_pending.push_back(std::move(pending));
    return !confirmed;
  }), nw.end());
  pending_yellow_ = std::move(next_pending);
  auto associate = [&](const New& n) {
    int best = -1;
    double bm = c.match;
    for (size_t j = 0; j < tracks_.size(); ++j) {
      if (tracks_[j].kind != n.kind) continue;
      const double m = overlap(tracks_[j], n, nullptr);
      if (m <= bm) { bm = m; best = int(j); }
    }
    return best;
  };
  // Rigid registration from every matched line, dashed dividers included: an
  // occluded exterior is corrected by the visible dashes of the same frame.
  {
    struct Pair { Vec2 p, foot, n; };
    std::vector<Pair> pairs;
    for (const auto& n : nw) {
      const int j = associate(n);
      if (j < 0) continue;
      std::vector<Hit> hits;
      overlap(tracks_[j], n, &hits);
      for (auto& h : hits)
        if (std::abs(h.lat) <= c.match) pairs.push_back({tracks_[j].pts[h.k].w, h.foot, h.n});
    }
    reg_pairs = int(pairs.size());
    if (pairs.size() >= 6) {
      const Vec2 o{P.x, P.y};
      double A[3][3] = {}, b[3] = {}, before = 0;
      for (auto& q : pairs) {
        const Vec2 r = q.p - o;
        const double J[3] = {dot(q.n, Vec2{-r.y, r.x}), q.n.x, q.n.y}, e = dot(q.n, q.foot - q.p);
        before += e * e;
        for (int u = 0; u < 3; ++u) {
          b[u] += J[u] * e;
          for (int v = 0; v < 3; ++v) A[u][v] += J[u] * J[v];
        }
      }
      // Ridge keeps an unobservable direction (parallel lines only) at zero.
      for (int u = 0; u < 3; ++u) A[u][u] += 1e-3 * pairs.size();
      double x[3] = {};
      {
        double M[3][4];
        for (int u = 0; u < 3; ++u) { for (int v = 0; v < 3; ++v) M[u][v] = A[u][v]; M[u][3] = b[u]; }
        bool ok = true;
        for (int col = 0; col < 3 && ok; ++col) {
          int piv = col;
          for (int r = col + 1; r < 3; ++r) if (std::abs(M[r][col]) > std::abs(M[piv][col])) piv = r;
          if (std::abs(M[piv][col]) < 1e-12) { ok = false; break; }
          for (int v = 0; v < 4; ++v) std::swap(M[col][v], M[piv][v]);
          for (int r = 0; r < 3; ++r) {
            if (r == col) continue;
            const double k = M[r][col] / M[col][col];
            for (int v = col; v < 4; ++v) M[r][v] -= k * M[col][v];
          }
        }
        if (ok) for (int u = 0; u < 3; ++u) x[u] = M[u][3] / M[u][u];
      }
      const double th = x[0], cs = std::cos(th), sn = std::sin(th);
      const Vec2 tr{x[1], x[2]};
      auto move = [&](Vec2 p) { const Vec2 r = p - o; return o + Vec2{cs * r.x - sn * r.y, sn * r.x + cs * r.y} + tr; };
      double after = 0;
      for (auto& q : pairs) { const double e = dot(q.n, q.foot - move(q.p)); after += e * e; }
      const double rms = std::sqrt(after / pairs.size());
      reg_th = th; reg_dx = tr.x; reg_dy = tr.y;
      // A wrong association cannot move memory: bounded, consistent and better fit only.
      if (std::abs(th) <= c.reg_turn && norm(tr) <= c.reg_shift && rms <= .02 && after <= before) {
        reg_used = true;
        for (auto& t : tracks_)
          for (auto& p : t.pts) {
            const double s = std::min(sigma_at(p, P, f.odo, c), c.sigma0 + rms);
            p.w = move(p.w);
            p.sigma = s; p.odo = f.odo; p.yaw = P.yaw;
          }
      }
    }
  }
  // Replace only the re-observed span. Keep head and tail of a matching line.
  std::vector<bool> touched(tracks_.size(), false);
  for (const auto& n : nw) {
    const int j = associate(n);
    std::vector<Point> fresh;
    for (auto q : n.w) fresh.push_back({q, f.stamp, f.odo, P.yaw, c.sigma0});
    if (j < 0) {
      tracks_.push_back({n.kind, std::move(fresh)});
      touched.push_back(true);
      continue;
    }
    auto& t = tracks_[size_t(j)];
    // A short fragment confirms the memory it overlaps but cannot reshape it.
    if (n.L < .10) { touched[size_t(j)] = true; continue; }
    // Keep the track's own point order (no re-sorting along the new line's
    // direction): head and tail stay as they were, the span in between is
    // replaced by the fresh points in the track's direction.
    std::vector<double> st(t.pts.size());
    std::vector<int> cls(t.pts.size());  // 0 head, 1 span, 2 tail, 3 apart
    int first = -1, last = -1;
    for (size_t k = 0; k < t.pts.size(); ++k) {
      const auto q = project_road(n.w, t.pts[k].w);
      st[k] = q.station;
      cls[k] = q.station < 0 ? 0 : q.station > n.L ? 2 : std::abs(q.lateral) > 3 * c.match ? 3 : 1;
      if (cls[k] == 1) { if (first < 0) first = int(k); last = int(k); }
    }
    const bool along = first >= 0 && last > first ? st[size_t(last)] >= st[size_t(first)]
                                                  : dot(t.pts.back().w - t.pts.front().w, n.w.back() - n.w.front()) >= 0;
    if (!along) std::reverse(fresh.begin(), fresh.end());
    std::vector<Point> before, after, apart;
    for (size_t k = 0; k < t.pts.size(); ++k) {
      if (cls[k] == 3) { apart.push_back(t.pts[k]); continue; }
      if (cls[k] == 1) continue;
      const bool lead = along ? cls[k] == 0 : cls[k] == 2;  // precedes the span in track order
      (lead ? before : after).push_back(t.pts[k]);
    }
    std::vector<Point> pts = std::move(before);
    pts.insert(pts.end(), fresh.begin(), fresh.end());
    pts.insert(pts.end(), after.begin(), after.end());
    t.pts = std::move(pts);
    touched[size_t(j)] = true;
    if (apart.size() >= 2) { tracks_.push_back({t.kind, std::move(apart)}); touched.push_back(true); }
  }
  // A span re-observed as part of another line is no longer separate memory.
  for (size_t j = 0; j < tracks_.size(); ++j) {
    if (touched[j]) continue;
    auto& t = tracks_[j];
    for (const auto& n : nw) {
      // A confirmed measured yellow supersedes the overlapping old dash.
      // Never erase measured yellow because of a conflicting dash.
      if (n.kind != t.kind &&
          !(n.kind == 'Y' && t.kind == 'D' && overlap(t, n, nullptr) <= c.match)) continue;
      t.pts.erase(std::remove_if(t.pts.begin(), t.pts.end(), [&](const Point& p) {
        if (p.w.x < n.b.x0 || p.w.x > n.b.x1 || p.w.y < n.b.y0 || p.w.y > n.b.y1) return false;
        const auto q = project_road(n.w, p.w);
        return q.station >= 0 && q.station <= n.L && std::abs(q.lateral) <= c.match;
      }), t.pts.end());
    }
  }
  prune();
}

std::vector<BoundaryLine> BoundaryMap::snapshot(const Pose2& now, double odo, double t, const BoundaryConfig& c) const {
  std::vector<BoundaryLine> out;
  for (const auto& tr : tracks_) {
    BoundaryLine cur;
    cur.kind = tr.kind;
    auto flush = [&] {
      if (cur.xy.size() >= 2) out.push_back(cur);
      cur.xy.clear(); cur.sigma.clear(); cur.remembered = false;
    };
    for (const auto& p : tr.pts) {
      const double s = sigma_at(p, now, odo, c);
      if (t - p.t > c.max_age || s > c.sigma_max) { flush(); continue; }
      const Vec2 q = now.to_local(p.w);
      if (!cur.xy.empty() && norm(q - cur.xy.back()) > .30) flush();
      cur.xy.push_back(q);
      cur.sigma.push_back(s);
      cur.remembered = cur.remembered || p.t < last_stamp_;
    }
    flush();
  }
  return out;
}

// ---------------- DrivableMask ----------------
namespace {
enum : uint8_t { kS = 1, kB = 2, kH = 4, kV = 8, kSH = 16, kSeed = 32 };
struct Grid {
  const MaskConfig& c;
  int nx, ny;
  std::vector<uint8_t> bits;
  double inv;
  Grid(const MaskConfig& m)
      : c(m), nx(int(std::ceil((m.x1 - m.x0) / m.res))), ny(int(std::ceil((m.y1 - m.y0) / m.res))),
        bits(size_t(nx) * ny, 0), inv(1 / m.res) {}
  Vec2 center(int i, int j) const { return {c.x0 + (i + .5) * c.res, c.y0 + (j + .5) * c.res}; }
  void mark(Vec2 q, uint8_t b) {
    const double fx = (q.x - c.x0) * inv, fy = (q.y - c.y0) * inv;
    if (fx < 0 || fy < 0 || fx >= nx || fy >= ny) return;
    bits[size_t(int(fy)) * nx + size_t(int(fx))] |= b;
  }
  // Dense sampling: a 4-connected fill cannot pass between marked cells.
  void segment(Vec2 a, Vec2 b, uint8_t bit) {
    const int n = std::max(1, int(std::ceil(norm(b - a) / (c.res / 3))));
    for (int k = 0; k <= n; ++k) mark(a + (b - a) * (double(k) / n), bit);
  }
  // Convex quad, scanline fill of cell centres (shared edges leave no gap).
  void quad(const Vec2 (&q)[4], uint8_t bit) {
    double y0 = kInf, y1 = -kInf;
    for (auto v : q) { y0 = std::min(y0, v.y); y1 = std::max(y1, v.y); }
    const int j0 = std::max(0, int(std::ceil((y0 - c.y0) * inv - .5))), j1 = std::min(ny - 1, int(std::floor((y1 - c.y0) * inv - .5)));
    for (int j = j0; j <= j1; ++j) {
      const double yc = c.y0 + (j + .5) * c.res;
      double x0 = kInf, x1 = -kInf;
      for (int k = 0, l = 3; k < 4; l = k++) {
        const Vec2 a = q[l], b = q[k];
        if ((a.y - yc) * (b.y - yc) > 0 || a.y == b.y) continue;
        const double x = a.x + (yc - a.y) * (b.x - a.x) / (b.y - a.y);
        x0 = std::min(x0, x); x1 = std::max(x1, x);
      }
      if (!(x1 >= x0)) continue;
      const int i0 = std::max(0, int(std::ceil((x0 - c.x0) * inv - .5 - 1e-9))), i1 = std::min(nx - 1, int(std::floor((x1 - c.x0) * inv - .5 + 1e-9)));
      uint8_t* r = &bits[size_t(j) * nx];
      for (int k = i0; k <= i1; ++k) r[k] |= bit;
    }
  }
  // Band of half width t on both sides of a polyline, one quad per segment
  // along shared vertex normals, no cap beyond either end.
  void band(const Polyline& p, const std::vector<Vec2>& n, double t, uint8_t bit) {
    for (size_t i = 0; i + 1 < p.size(); ++i) {
      const Vec2 q[4] = {p[i] + n[i] * t, p[i + 1] + n[i + 1] * t, p[i + 1] - n[i + 1] * t, p[i] - n[i] * t};
      quad(q, bit);
    }
  }
};
// Two-pass chamfer distance [m] to cells where dist was set to 0 (3-4 metric,
// padded grid: no bounds test in the inner loops).
void chamfer(std::vector<float>& d, int nx, int ny, double res) {
  const int W = nx + 2, H = ny + 2;
  std::vector<float> e(size_t(W) * H, 1e3f);
  for (int j = 0; j < ny; ++j) std::copy(d.begin() + size_t(j) * nx, d.begin() + size_t(j + 1) * nx, e.begin() + size_t(j + 1) * W + 1);
  const float r1 = float(res), r2 = float(res * std::sqrt(2.));
  for (int j = 1; j <= ny; ++j) {
    float* r = &e[size_t(j) * W];
    const float* u = r - W;
    for (int i = 1; i <= nx; ++i)
      r[i] = std::min(std::min(std::min(r[i], r[i - 1] + r1), std::min(u[i] + r1, u[i - 1] + r2)), u[i + 1] + r2);
  }
  for (int j = ny; j >= 1; --j) {
    float* r = &e[size_t(j) * W];
    const float* v = r + W;
    for (int i = nx; i >= 1; --i)
      r[i] = std::min(std::min(std::min(r[i], r[i + 1] + r1), std::min(v[i] + r1, v[i + 1] + r2)), v[i - 1] + r2);
  }
  for (int j = 0; j < ny; ++j) std::copy(e.begin() + size_t(j + 1) * W + 1, e.begin() + size_t(j + 1) * W + 1 + nx, d.begin() + size_t(j) * nx);
}
}  // namespace

int DrivableMask::index(Vec2 q) const {
  const int i = int(std::floor((q.x - c_.x0) / c_.res)), j = int(std::floor((q.y - c_.y0) / c_.res));
  return i >= 0 && j >= 0 && i < nx_ && j < ny_ ? j * nx_ + i : -1;
}
Coverage DrivableMask::cell(Vec2 q) const {
  const int k = index(q);
  if (k < 0) return Coverage::Unknown;
  return label_[size_t(k)] == 1 ? Coverage::Inside : label_[size_t(k)] >= 2 ? Coverage::Outside : Coverage::Unknown;
}
double DrivableMask::barrier_distance(Vec2 q) const {
  const int k = index(q);
  return k < 0 ? 0. : double(bd_[size_t(k)]);
}

std::shared_ptr<const DrivableMask> DrivableMask::build(const std::vector<BoundaryLine>& lines, const Footprint& fp,
                                                        const MaskConfig& c) {
  const auto t0 = std::chrono::steady_clock::now();
  auto m = std::make_shared<DrivableMask>();
  m->c_ = c;
  Grid g(c);
  m->nx_ = g.nx;
  m->ny_ = g.ny;
  const double R = c.support, w = c.lane_width;
  // Coarse copies for band filling. Barriers keep the measured vertices.
  std::vector<Polyline> coarse(lines.size());
  for (size_t i = 0; i < lines.size(); ++i) {
    coarse[i] = resample(lines[i].xy, .04);
    if (coarse[i].size() >= 2 && norm(coarse[i].back() - lines[i].xy.back()) > 1e-6) coarse[i].push_back(lines[i].xy.back());
  }
  auto body = [&](Vec2 q, double m) {
    return q.x >= -fp.rear - m && q.x <= fp.front + m && std::abs(q.y) <= fp.half + m;
  };
  // 1) Support: every road point lies within one lane width beside some
  //    painted line. Unsupported space (beside or beyond the lines) stays
  //    Unknown: never driven, never a wall.
  for (const auto& p : coarse) {
    if (p.size() < 2) continue;
    g.band(p, vertex_normals(p), R - c.res, kS);  // one cell inside: grid quantization never widens the support
    // Near end inside the camera's first rows: the observed rows between the
    // BEV start and that end lie within R of the paint too. Half disc on the
    // vehicle's side of the end tangent only, never behind the BEV start, so
    // nothing beyond the line's extension or in the blind zone is supported.
    const bool head = norm(p.front()) <= norm(p.back());
    const Vec2 e = head ? p.front() : p.back();
    if (e.x < c.blind_x || e.x > c.blind_x + c.near_gap) continue;
    const size_t k = std::min<size_t>(3, p.size() - 1);
    const Vec2 t = head ? p[k] - p[0] : p[p.size() - 1 - k] - p.back();
    const double side = cross(t, Vec2{0, 0} - e), r = R - c.res;
    if (std::abs(side) < 1e-9) continue;
    for (int j = std::max(0, int((e.y - r - c.y0) / c.res)); j <= std::min(g.ny - 1, int((e.y + r - c.y0) / c.res)); ++j)
      for (int i = std::max(0, int((c.blind_x - c.x0) / c.res)); i <= std::min(g.nx - 1, int((e.x + r - c.x0) / c.res)); ++i) {
        const Vec2 q = g.center(i, j);
        if (q.x >= c.blind_x && norm(q - e) <= r && cross(t, q - e) * side > 0) g.bits[size_t(j) * g.nx + i] |= kS;
      }
  }
  // 2) Yellow: measured barrier, exact segments with their uncertainty.
  for (size_t li = 0; li < lines.size(); ++li) {
    const auto& L = lines[li];
    if (L.kind != 'Y') continue;
    for (size_t i = 0; i + 1 < L.xy.size(); ++i) {
      const double s = std::max(i < L.sigma.size() ? L.sigma[i] : c.sigma0, i + 1 < L.sigma.size() ? L.sigma[i + 1] : c.sigma0);
      m->bars_.push_back({L.xy[i], L.xy[i + 1], std::max(0., s - c.sigma0), false});
      g.segment(L.xy[i], L.xy[i + 1], kH);
    }
  }
  //    Far side of a yellow line (away from the road the vehicle is on) is
  //    outside, up to R from the line and never across another yellow line.
  //    Side at the point nearest the axle; each yellow line crossed on the way
  //    flips it.
  const int reach = int(R / c.res);
  std::vector<int> depth(g.bits.size(), -1), seg(g.bits.size(), 0), open;
  std::vector<int> road_side(lines.size(), 0);  // +1: road on the line's left (+normal), -1: right
  for (size_t li = 0; li < lines.size(); ++li) {
    if (lines[li].kind != 'Y') continue;
    const auto& p = coarse[li];
    if (p.size() < 2) continue;
    double best = kInf;
    Vec2 foot{}, tan{};
    for (size_t i = 0; i + 1 < p.size(); ++i) {
      const Vec2 v = p[i + 1] - p[i];
      const double LL = dot(v, v);
      if (LL < 1e-12) continue;
      const double u = clip(dot(Vec2{} - p[i], v) / LL, 0., 1.);
      const Vec2 q = p[i] + v * u;
      // Chord over about +-0.2 m: painted zigzags and noisy vertices cannot
      // turn the side, also when the vehicle is behind the line's start.
      if (norm(q) < best) { best = norm(q); foot = q; tan = p[std::min(p.size() - 1, i + 6)] - p[i > 4 ? i - 5 : 0]; }
    }
    const double cr = cross(tan * (1 / std::max(1e-9, norm(tan))), Vec2{} - foot);
    if (std::abs(cr) < .03) continue;  // vehicle on the line: side undetermined, no outside strip
    int side = cr > 0 ? 1 : -1;
    for (size_t lj = 0; lj < lines.size(); ++lj) {
      if (lj == li || lines[lj].kind != 'Y') continue;
      const auto& o = lines[lj].xy;
      // A piece lying against this line (double detection, zigzag) is the same
      // boundary, not a separate one between it and the vehicle.
      for (size_t i = 0; i + 1 < o.size(); ++i)
        if (proper_cross({}, foot, o[i], o[i + 1])) {
          const double u = cross(o[i] - Vec2{}, o[i + 1] - o[i]) / cross(foot, o[i + 1] - o[i]);
          if ((1 - u) * norm(foot) > .10) side = -side;
        }
    }
    if ((cr > 0 ? 1 : -1) == side) road_side[li] = side;  // faces the vehicle's own road directly
    // Bounded 4-connected flood from just beyond the line; yellow cells block,
    // and the flood never wraps around an end onto the vehicle's side.
    const double ext = length(p) >= .10 ? std::min(.20, .5 * length(p)) : 0.;
    // End directions over about 0.4 m: a painted zigzag does not tilt them.
    const size_t m6 = std::min<size_t>(p.size() - 1, 10);
    const Vec2 head = p[m6] - p[0], tail = p.back() - p[p.size() - 1 - m6];
    // No continuation at an end beside the body (camera blind zone): the body
    // there is measured by its own position, not by an extrapolated line.
    const double near_end = fp.front + c.blind_x, nh = norm(head), nt = norm(tail);
    const bool head_near = norm(p[0]) < near_end, tail_near = norm(p.back()) < near_end;
    // Nearest segment searched near the parent cell's segment (the flood moves
    // one cell at a time); this limits only the outside strip, never a barrier.
    auto far_side = [&](Vec2 q, int& hint) {
      double bd = kInf, cq = 0, beyond = 0;
      const size_t i0 = size_t(std::max(0, hint - 3)), i1 = std::min(p.size() - 1, size_t(hint + 4));
      for (size_t i = i0; i < i1; ++i) {
        const Vec2 v = p[i + 1] - p[i];
        const double LL = dot(v, v);
        if (LL < 1e-12) continue;
        const double ur = dot(q - p[i], v) / LL, u = clip(ur, 0., 1.);
        const Vec2 e = q - (p[i] + v * u);
        const double d = dot(e, e);  // squared
        if (d >= bd) continue;
        bd = d;
        hint = int(i);
        cq = cross(v, q - (p[i] + v * u));
        beyond = 0;
        // Beyond an end: a short continuation along the end direction.
        if (i == 0 && ur < 0 && nh > 1e-6) {
          beyond = head_near ? kInf : -dot(q - p[0], head) / nh;
          cq = cross(head, q - p[0]);
        } else if (i + 2 == p.size() && ur > 1 && nt > 1e-6) {
          beyond = tail_near ? kInf : dot(q - p.back(), tail) / nt;
          cq = cross(tail, q - p.back());
        }
      }
      return beyond <= ext && cq * side < 0;
    };
    for (int k : open) depth[size_t(k)] = -1;  // reset only what the previous line touched
    open.clear();
    const auto n = vertex_normals(p);
    for (size_t i = 0; i < p.size(); ++i) {
      const Vec2 q = p[i] - n[i] * (side * 1.5 * c.res);
      const int a = int(std::floor((q.x - c.x0) / c.res)), b = int(std::floor((q.y - c.y0) / c.res));
      if (a < 0 || b < 0 || a >= g.nx || b >= g.ny) continue;
      const size_t k = size_t(b) * g.nx + a;
      int h = int(std::min(i, p.size() - 2));
      if ((g.bits[k] & kH) || depth[k] >= 0 || !far_side(q, h)) continue;
      depth[k] = 0;
      seg[k] = h;
      open.push_back(int(k));
    }
    for (size_t head = 0; head < open.size(); ++head) {
      const int k = open[head];
      g.bits[size_t(k)] |= kSH;
      if (depth[size_t(k)] >= reach) continue;
      const int i = k % g.nx, j = k / g.nx;
      const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
      for (auto& d : nb) {
        const int a = i + d[0], b = j + d[1];
        if (a < 0 || b < 0 || a >= g.nx || b >= g.ny) continue;
        const size_t q = size_t(b) * g.nx + a;
        int h = seg[size_t(k)];
        if (depth[q] >= 0 || (g.bits[q] & kH) || !far_side(g.center(a, b), h)) continue;
        depth[q] = depth[size_t(k)] + 1;
        seg[q] = h;
        open.push_back(int(q));
      }
    }
  }
  //    Between two facing yellow boundaries (at most 3 lanes apart [가정 트랙 최대 차로 수]) the road
  //    surface is observed as such even where its dividers are hidden.
  {
    const double wmax = 3 * w + .10;
    std::vector<double> reach(0);
    for (size_t li = 0; li < lines.size(); ++li) {
      if (!road_side[li]) continue;
      const auto& p = coarse[li];
      const auto n = vertex_normals(p);
      reach.assign(p.size(), -1);
      for (size_t i = 0; i < p.size(); ++i) {
        const Vec2 d = n[i] * double(road_side[li]);
        double best = kInf;
        for (size_t lj = 0; lj < lines.size(); ++lj) {
          if (lj == li || lines[lj].kind != 'Y') continue;
          const auto& o = coarse[lj];
          for (size_t k = 0; k + 1 < o.size(); ++k) {
            const Vec2 e = o[k + 1] - o[k];
            const double den = cross(d, e);
            if (std::abs(den) < 1e-9) continue;
            const double t = cross(o[k] - p[i], e) / den, u = cross(o[k] - p[i], d) / den;
            if (t > .05 && t <= wmax && u >= 0 && u <= 1) best = std::min(best, t);
          }
        }
        if (std::isfinite(best)) reach[i] = best;
      }
      for (size_t i = 0; i + 1 < p.size(); ++i) {
        if (reach[i] < 0 || reach[i + 1] < 0) continue;
        const Vec2 q[4] = {p[i], p[i + 1], p[i + 1] + n[i + 1] * (road_side[li] * reach[i + 1]), p[i] + n[i] * (road_side[li] * reach[i])};
        g.quad(q, kS);
      }
    }
  }
  // 3) Inferred boundaries. A dashed divider has a lane of width w on both
  //    sides: an unobserved exterior (occluded yellow) is the dash offset by w,
  //    unless an observed line is already there. A piece contradicted by the
  //    vehicle's own footprint is not evidence and is dropped (measured yellow
  //    lines and obstacles never are).
  auto near_other = [&](Vec2 q, size_t self) {
    for (size_t lj = 0; lj < coarse.size(); ++lj) {
      if (lj == self) continue;
      for (auto o : coarse[lj])
        if (norm(o - q) < .5 * w) return true;
    }
    return false;
  };
  // A real mark further along the same cross section takes precedence
  // over a fabricated one-lane offset. This matters where the exterior
  // diverges at the 1->3 expansion. Only actual segment intersections count;
  // a disconnected point ahead/behind is not a cross-section neighbour.
  auto across_mark = [&](Vec2 p, Vec2 n, size_t self) {
    for (size_t lj = 0; lj < coarse.size(); ++lj) {
      if (lj == self) continue;
      const auto& l = coarse[lj];
      for (size_t k = 1; k < l.size(); ++k) {
        const Vec2 e = l[k] - l[k-1];
        const double len = norm(e), den = cross(n, e);
        if (len < 1e-6 || std::abs(den) < .60 * len) continue;
        const double d = cross(l[k-1]-p, e)/den;
        const double u = cross(l[k-1]-p, n)/den;
        if (d >= .35*w && d <= 3*w+.10 && u >= 0. && u <= 1.) return true;
      }
    }
    return false;
  };
  auto add_inferred = [&](const Polyline& piece) {
    for (auto q : piece) if (body(q, .05)) return;
    for (size_t i = 0; i + 1 < piece.size(); ++i) {
      m->bars_.push_back({piece[i], piece[i + 1], 0., true});
      g.segment(piece[i], piece[i + 1], kV);
    }
  };
  for (size_t li = 0; li < lines.size(); ++li) {
    if (lines[li].kind != 'D' || coarse[li].size() < 2) continue;
    const auto& p = coarse[li];
    const auto n = vertex_normals(p);
    for (int s : {1, -1}) {
      Polyline piece;
      for (size_t i = 0; i < p.size(); ++i) {
        const Vec2 q = p[i] + n[i] * (s * w);
        if (near_other(q, li) || across_mark(p[i], n[i] * double(s), li)) {
          add_inferred(piece);
          piece.clear();
        } else {
          piece.push_back(q);
        }
      }
      add_inferred(piece);
    }
  }
  // A gap inside one yellow boundary (occlusion) is bridged when both parts
  // are aligned. Same rule as dashed fragments.
  for (size_t a = 0; a < lines.size(); ++a)
    for (size_t b = 0; b < lines.size(); ++b) {
      if (a == b || lines[a].kind != 'Y' || lines[b].kind != 'Y' || lines[a].xy.size() < 2 || lines[b].xy.size() < 2)
        continue;
      const auto &A = lines[a].xy, &B = lines[b].xy;
      const Vec2 e = A.back(), s = B.front(), gap = s - e;
      const double d = norm(gap);
      if (d < .02 || d > .50) continue;
      const Vec2 ta = A.back() - A[A.size() > 4 ? A.size() - 4 : 0], tb = B[std::min<size_t>(B.size() - 1, 3)] - B.front();
      const double aa = std::atan2(ta.y, ta.x), ab = std::atan2(tb.y, tb.x), ag = std::atan2(gap.y, gap.x);
      if (std::abs(wrap(aa - ab)) > .35 || std::abs(wrap(ag - aa)) > .35 || std::abs(wrap(ag - ab)) > .35) continue;
      add_inferred({e, s});
    }
  // Fill a missing near-field seam only. Never enlarge an already connected
  // first row (including the angled-yellow regression). Measured and inferred
  // barriers remain in force. Additional support cannot cross a nearby yellow
  // endpoint's tangent on its exterior side.
  {
    const int ir = int((c.blind_x + 1.5 * c.res - c.x0) / c.res);
    const int jc = int((0. - c.y0) / c.res);
    const uint8_t blocked = kH | kV | kSH;
    if (ir >= 0 && ir < g.nx && jc >= 0 && jc < g.ny &&
        !(g.bits[size_t(jc) * g.nx + ir] & (kS | blocked))) {
      const double r = R - c.res;
      struct NearEdge { Vec2 end, tangent; double side; };
      std::vector<NearEdge> edges;
      for (size_t li = 0; li < coarse.size(); ++li) {
        const auto& p = coarse[li];
        if (lines[li].kind != 'Y' || p.size() < 2) continue;
        const bool head = norm(p.front()) <= norm(p.back());
        const Vec2 e = head ? p.front() : p.back();
        const size_t k = std::min<size_t>(10, p.size() - 1);
        const Vec2 t = head ? p[k] - p[0] : p[p.size() - 1 - k] - p.back();
        if (e.x < c.blind_x || e.x > c.blind_x + r || norm(t) < .04) continue;
        const Vec2 u = t * (1. / norm(t));
        const double side = cross(u, Vec2{} - e);
        if (std::abs(side) > c.res) edges.push_back({e, u, side});
      }
      for (size_t li = 0; li < coarse.size(); ++li) {
        const auto& p = coarse[li];
        if (lines[li].kind != 'D' || p.size() < 2 || length(p) < .10) continue;
        const bool head = norm(p.front()) <= norm(p.back());
        const Vec2 e = head ? p.front() : p.back();
        const size_t k = std::min<size_t>(3, p.size() - 1);
        const Vec2 t = head ? p[k] - p[0] : p[p.size() - 1 - k] - p.back();
        if (e.x < c.blind_x || e.x > c.blind_x + r ||
            norm(t) < 1e-6 || std::abs(t.x) < .80 * norm(t)) continue;
        for (int j = std::max(0, int((e.y-r-c.y0)/c.res)); j <= std::min(g.ny-1, int((e.y+r-c.y0)/c.res)); ++j)
          for (int i = std::max(0, int((c.blind_x-c.x0)/c.res)); i <= std::min(g.nx-1, int((e.x-c.x0)/c.res)); ++i) {
            const Vec2 q = g.center(i,j);
            auto& bits = g.bits[size_t(j)*g.nx+i];
            if (q.x < c.blind_x || q.x > e.x || norm(q-e) > r || (bits & blocked)) continue;
            bool exterior = false;
            for (const auto& b : edges)
              if (norm(q-b.end) <= r && dot(q-b.end,b.tangent) < 0 &&
                  cross(b.tangent,q-b.end)*b.side < 0) { exterior = true; break; }
            if (!exterior) bits |= kS;
          }
      }
    }
  }
  // 4) Camera blind strip between the body and the first BEV row. Behind the
  //    axle: the body's own lateral extent. Ahead: widened linearly from the
  //    body to the supported, unblocked run of the first BEV row around the
  //    vehicle axis (the road continues between them). Barriers still apply
  //    inside it.
  const uint8_t block = kH | kV | kSH;
  const double hc = .71 * c.res, side0 = fp.half + c.blind_margin;
  double run_l = side0, run_r = side0, row_x = c.blind_x, row_end = c.blind_x + .5 * c.res;
  {
    const int ir = int((c.blind_x + 1.5 * c.res - c.x0) / c.res), jc = int((0. - c.y0) / c.res);
    auto open_cell = [&](int j) { const uint8_t v = g.bits[size_t(j) * g.nx + ir]; return (v & kS) && !(v & block); };
    if (ir >= 0 && ir < g.nx && jc >= 0 && jc < g.ny && open_cell(jc)) {
      int jl = jc, jr = jc;
      while (jl + 1 < g.ny && open_cell(jl + 1)) ++jl;
      while (jr - 1 >= 0 && open_cell(jr - 1)) --jr;
      run_l = std::max(side0, g.center(ir, jl).y - c.res / 2);
      run_r = std::max(side0, -(g.center(ir, jr).y + c.res / 2));
      // The strip overlaps the first row by one cell: no seam. With no
      // supported first row it stops at the BEV start.
      row_x = g.center(ir, jc).x;
      row_end = row_x + .5 * c.res;
    }
  }
  const double reach_x = std::max(row_x, fp.front) + c.res, reach_y = std::max(run_l, run_r) + c.res;
  for (int j = std::max(0, int((-reach_y - c.y0) / c.res) - 1); j < std::min(g.ny, int((reach_y - c.y0) / c.res) + 2); ++j)
    for (int i = std::max(0, int((-fp.rear - c.x0) / c.res) - 2); i < std::min(g.nx, int((reach_x - c.x0) / c.res) + 2); ++i) {
      const Vec2 q = g.center(i, j);
      auto& b = g.bits[size_t(j) * g.nx + i];
      if (q.x >= -fp.rear - hc && q.x <= row_end) {  // no supported row: stop at the BEV start
        const double w = clip(q.x / row_x, 0., 1.);
        const double l = (1 - w) * side0 + w * run_l, r = (1 - w) * side0 + w * run_r;
        if (q.y <= l && q.y >= -r) b |= kB;
      }
      // Cells overlapping the body (centre within half a diagonal): a body
      // edge on a cell boundary is still on the vehicle's own cells.
      if (body(q, hc)) b |= kSeed;
    }
  // 5) Connected from the current body without crossing any barrier. The body
  //    position never removes a barrier or an outside strip.
  m->label_.assign(g.bits.size(), 0);
  open.clear();
  for (size_t k = 0; k < g.bits.size(); ++k)
    if ((g.bits[k] & kSeed) && !(g.bits[k] & block)) {
      m->label_[k] = 1;
      open.push_back(int(k));
    }
  for (size_t head = 0; head < open.size(); ++head) {
    const int k = open[head];
    const int i = k % g.nx, j = k / g.nx;
    const int nb[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (auto& d : nb) {
      const int a = i + d[0], b = j + d[1];
      if (a < 0 || b < 0 || a >= g.nx || b >= g.ny) continue;
      const size_t q = size_t(b) * g.nx + a;
      if (m->label_[q] || (g.bits[q] & block) || !(g.bits[q] & (kS | kB))) continue;
      m->label_[q] = 1;
      open.push_back(int(q));
    }
  }
  for (size_t k = 0; k < g.bits.size(); ++k) {
    if (m->label_[k] == 1) ++m->n_inside;
    else if (g.bits[k] & block) m->label_[k] = (g.bits[k] & kSH) ? 3 : 2;
  }
  // 6) Distance to the nearest barrier cell (two-pass chamfer, metres).
  m->bd_.assign(g.bits.size(), 1e3f);
  for (size_t k = 0; k < g.bits.size(); ++k)
    if (g.bits[k] & (kH | kV)) m->bd_[k] = 0;
  chamfer(m->bd_, g.nx, g.ny, c.res);
  // Spatial index of exact barrier segments (.20 m buckets).
  m->bx_ = int(std::ceil((c.x1 - c.x0) / .20)) + 1;
  m->by_ = int(std::ceil((c.y1 - c.y0) / .20)) + 1;
  m->buckets_.assign(size_t(m->bx_) * m->by_, {});
  for (size_t k = 0; k < m->bars_.size(); ++k) {
    Bounds bb;
    bb.add(m->bars_[k].a);
    bb.add(m->bars_[k].b);
    const int i0 = std::max(0, int(std::floor((bb.x0 - c.x0) / .20))), i1 = std::min(m->bx_ - 1, int(std::floor((bb.x1 - c.x0) / .20)));
    const int j0 = std::max(0, int(std::floor((bb.y0 - c.y0) / .20))), j1 = std::min(m->by_ - 1, int(std::floor((bb.y1 - c.y0) / .20)));
    for (int j = j0; j <= j1; ++j)
      for (int i = i0; i <= i1; ++i) m->buckets_[size_t(j) * m->bx_ + i].push_back(int(k));
  }
  m->build_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return m;
}

// Exact body test against barrier segments. A measured yellow line allows the
// inset overlap reduced by its uncertainty; an inferred boundary allows none.
bool DrivableMask::hits(const Pose2& p, const Footprint& fp, double inset, bool measured_only) const {
  const double cs = std::cos(p.yaw), sn = std::sin(p.yaw);
  Bounds bb;
  for (double x : {-fp.rear, fp.front})
    for (double y : {-fp.half, fp.half}) bb.add({p.x + cs * x - sn * y, p.y + sn * x + cs * y});
  const int i0 = int(std::floor((bb.x0 - c_.x0) / .20)), i1 = int(std::floor((bb.x1 - c_.x0) / .20));
  const int j0 = int(std::floor((bb.y0 - c_.y0) / .20)), j1 = int(std::floor((bb.y1 - c_.y0) / .20));
  std::vector<int> seen;
  auto test = [&](const Barrier& b) {
    if (measured_only && b.inferred) return false;
    const double m = b.inferred ? 0. : std::max(0., inset - b.excess);
    auto local = [&](Vec2 q) { const Vec2 d = q - Vec2{p.x, p.y}; return Vec2{cs * d.x + sn * d.y, -sn * d.x + cs * d.y}; };
    return seg_box(local(b.a), local(b.b), -fp.rear + m, fp.front - m, -fp.half + m, fp.half - m);
  };
  const bool inside_grid = i0 >= 0 && j0 >= 0 && i1 < bx_ && j1 < by_;
  if (!inside_grid) {
    for (const auto& b : bars_) if (test(b)) return true;
    return false;
  }
  for (int j = j0; j <= j1; ++j)
    for (int i = i0; i <= i1; ++i)
      for (int k : buckets_[size_t(j) * bx_ + i]) {
        if (std::find(seen.begin(), seen.end(), k) != seen.end()) continue;
        seen.push_back(k);
        if (test(bars_[size_t(k)])) return true;
      }
  return false;
}

bool DrivableMask::axle_outside(const Pose2& p) const {
  const Vec2 q{p.x, p.y};
  const int k = index(q);
  // Rear-axle departure, not paint/body contact. Two cells of measured
  // exterior separate a real departure from a raster-edge ambiguity.
  return k >= 0 && label_[size_t(k)] == 3 && barrier_distance(q) > 2 * c_.res;
}

Coverage DrivableMask::check(const Pose2& p, const Footprint& fp, double inset) const {
  const double cs = std::cos(p.yaw), sn = std::sin(p.yaw);
  auto at = [&](double x, double y) { return Vec2{p.x + cs * x - sn * y, p.y + sn * x + cs * y}; };
  // Distance-field pre-check: three discs cover the body. Clear of every
  // barrier by more than the disc radius plus one cell -> no exact test needed.
  const double L = fp.front + fp.rear, rc = std::hypot(L / 6, fp.half) + 1.5 * c_.res;
  bool near = false;
  for (double x : {-fp.rear + L / 6, -fp.rear + L / 2, fp.front - L / 6}) {
    const Vec2 q = at(x, 0);
    if (index(q) < 0 || barrier_distance(q) <= rc) near = true;
  }
  if (near && hits(p, fp, inset, false)) return Coverage::Outside;
  // Labels away from barriers decide the rest (outside strip, unobserved space).
  bool unknown = false;
  for (double x : {-fp.rear, (fp.front - fp.rear) / 2, fp.front})
    for (double y : {-fp.half, 0., fp.half}) {
      if (x == (fp.front - fp.rear) / 2 && y == 0.) continue;
      const Vec2 q = at(x, y);
      const auto lab = cell(q);
      if (lab == Coverage::Outside) {
        if (index(q) < 0 || barrier_distance(q) > inset + 2 * c_.res) return Coverage::Outside;
      } else if (lab == Coverage::Unknown) {
        unknown = true;
      }
    }
  return unknown ? Coverage::Unknown : Coverage::Inside;
}

TrackLayout track_layout(const std::vector<BoundaryLine>& lines, double w) {
  TrackLayout out;
  if (!(w > .1)) return out;
  // The dividers define the forward axis in the multi-lane obstacle zone.
  // Do not use the extrapolated ego reference or a slanted exterior.
  // If no coherent divider is available, retain the ordinary planner.
  Vec2 sum{};
  double weight = 0.;
  for (const auto& l : lines) {
    if (l.kind != 'D' || l.xy.size() < 2) continue;
    Vec2 d = l.xy.back() - l.xy.front();
    const double len = norm(d);
    if (len < .12 || std::abs(d.x) < .35*len) continue;
    if (d.x < 0.) d = d * -1.;
    sum = sum + d;
    weight += len;
  }
  if (weight < .12 || norm(sum) < .85*weight) return out;
  out.forward = sum * (1./norm(sum));
  const Vec2 normal{-out.forward.y, out.forward.x};
  // Physical intersections at each longitudinal slice. A Y/Y single lane
  // can coexist with Y/D, D/D, D/Y further ahead. No global width median.
  struct Mark { double d; char kind; };
  for (int i = -4; i <= 32; ++i) {
    const double station = i*.10;
    std::vector<Mark> marks;
    for (const auto& l : lines)
      for (size_t k = 1; k < l.xy.size(); ++k) {
        const Vec2 a = l.xy[k-1], b = l.xy[k];
        const double sa = dot(a,out.forward), sb = dot(b,out.forward);
        if (std::abs(sb-sa) < 1e-7 ||
            station < std::min(sa,sb) || station > std::max(sa,sb)) continue;
        const Vec2 q = a + (b-a)*((station-sa)/(sb-sa));
        marks.push_back({dot(q,normal),l.kind});
      }
    std::sort(marks.begin(), marks.end(), [](const Mark& a,const Mark& b){return a.d < b.d;});
    std::vector<Mark> unique;
    for (auto m : marks) {
      if (!unique.empty() && m.d-unique.back().d < .08) {
        if (m.kind=='Y') unique.back()=m;
      } else unique.push_back(m);
    }
    if (unique.empty()) continue;
    TrackSection row{station,{}};
    // Sorted right to left. Only adjacent, width-compatible measured marks
    // get a role. No inferred lane receives a 1/2/3 label.
    for (size_t k = 1; k < unique.size(); ++k) {
      const auto& r = unique[k-1];
      const auto& l = unique[k];
      const double width = l.d-r.d;
      if (width < .60*w || width > 1.40*w) continue;
      LaneRole role = LaneRole::Unknown;
      if (l.kind=='Y' && r.kind=='Y') role=LaneRole::Single;
      else if (l.kind=='Y' && r.kind=='D') role=LaneRole::Left;
      else if (l.kind=='D' && r.kind=='D') role=LaneRole::Middle;
      else if (l.kind=='D' && r.kind=='Y') role=LaneRole::Right;
      row.lanes.push_back({r.d,l.d,role});
    }
    // One observed divider proves one adjacent lane on either side; any
    // unobserved outer paint remains inferred and is NOT a measured wall.
    // Only the existing DrivableMask may authorize actual traversal.
    if (unique.front().kind=='D')
      row.lanes.push_back({unique.front().d-w,unique.front().d,LaneRole::Unknown});
    if (unique.back().kind=='D')
      row.lanes.push_back({unique.back().d,unique.back().d+w,LaneRole::Unknown});
    if (!row.lanes.empty()) out.sections.push_back(std::move(row));
  }
  return out;
}

double TrackLayout::lane_error(Vec2 q) const {
  if (sections.empty()) return 0.;
  const double s=dot(q,forward);
  auto it=std::lower_bound(sections.begin(),sections.end(),s,
      [](const TrackSection& row,double v){return row.s<v;});
  if (it==sections.end()) --it;
  else if (it!=sections.begin() && s-(it-1)->s < it->s-s) --it;
  const double d=dot(q,Vec2{-forward.y,forward.x});
  double err=kInf;
  for (const auto& l:it->lanes) err=std::min(err,std::abs(d-.5*(l.left+l.right)));
  return std::isfinite(err) ? err : 0.;
}

std::vector<double> lane_slots(const Polyline& center, const std::vector<BoundaryLine>& lines, double w, double* dl,
                               double* dr) {
  std::vector<std::pair<double, char>> off;
  if (center.size() < 2) return {};
  for (const auto& l : lines) {
    std::vector<double> v, all;
    for (auto q : l.xy) {
      const double d = project_road(center, q).lateral;
      all.push_back(d);
      if (q.x > .45 && q.x < 1.3) v.push_back(d);
    }
    auto& u = v.size() >= 3 ? v : all;
    if (u.empty()) continue;
    std::nth_element(u.begin(), u.begin() + u.size() / 2, u.end());
    off.push_back({u[u.size() / 2], l.kind});
  }
  if (off.empty()) return {};
  std::sort(off.begin(), off.end());
  // Same physical line (memory and new view, or split pieces).
  std::vector<std::pair<double, char>> s;
  for (auto& o : off) {
    if (!s.empty() && o.first - s.back().first < .10) {
      if (o.second == 'Y') s.back().second = 'Y';
      continue;
    }
    s.push_back(o);
  }
  const double v = project_road(center, {}).lateral;
  // Lanes of the vehicle's own road only: nothing beyond the first yellow
  // boundary on either side (another road or the outside).
  {
    size_t lo = 0, hi = s.size() - 1;
    for (size_t i = 0; i < s.size(); ++i)
      if (s[i].second == 'Y' && s[i].first <= v) lo = i;
    for (size_t i = s.size(); i-- > 0;)
      if (s[i].second == 'Y' && s[i].first >= v) hi = i;
    if (lo > hi) return {};
    s = std::vector<std::pair<double, char>>(s.begin() + long(lo), s.begin() + long(hi) + 1);
  }
  std::vector<double> slots;
  for (size_t i = 0; i + 1 < s.size(); ++i) {
    const double g = s[i + 1].first - s[i].first;
    if (g < .6 * w) continue;
    const int n = std::max(1, int(std::lround(g / w)));
    for (int k = 0; k < n; ++k) slots.push_back(s[i].first + (k + .5) * g / n);
  }
  if (s.front().second == 'D') slots.push_back(s.front().first - w / 2);
  if (s.back().second == 'D') slots.push_back(s.back().first + w / 2);
  // The lane holding the vehicle beside a single observed line.
  bool ego = false;
  for (double l : slots) ego = ego || std::abs(l - v) <= .6 * w;
  if (!ego) {
    const auto& near = *std::min_element(s.begin(), s.end(), [&](auto& a, auto& b) {
      return std::abs(a.first - v) < std::abs(b.first - v); });
    slots.push_back(near.first + (v > near.first ? w / 2 : -w / 2));
  }
  std::sort(slots.begin(), slots.end(), [&](double a, double b) { return std::abs(a - v) < std::abs(b - v); });
  if (dl) *dl = *std::max_element(slots.begin(), slots.end()) + w / 2;
  if (dr) *dr = *std::min_element(slots.begin(), slots.end()) - w / 2;
  return slots;
}
}  // namespace tt02
