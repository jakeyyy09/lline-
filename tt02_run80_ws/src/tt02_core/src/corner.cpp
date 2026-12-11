#include "tt02_core/corner.hpp"
#include "tt02_core/numeric.hpp"

namespace tt02 {
namespace {
using A4 = std::array<double, 4>;
double quant(std::vector<double> a, double q) { std::sort(a.begin(), a.end()); double x = q * (a.size() - 1); size_t i = size_t(x); return a[i] + (a[std::min(i + 1, a.size() - 1)] - a[i]) * (x - i); }
double wrap2(double a) { double x = std::fmod(a + kPi, 2 * kPi); return (x < 0 ? x + 2 * kPi : x) - kPi; }
std::vector<Vec2> resample61(const Polyline& data, double minlen, int lo, int hi, double& total) {
  std::vector<Vec2> p; std::vector<double> s;
  for (auto& a : data) { if (!finite(a)) return {}; s.push_back(p.empty() ? 0. : s.back() + norm(a - p.back())); p.push_back(a); }
  if (p.empty()) return {};
  total = s.back(); if (total < minlen) return {};
  int m = std::min(hi, std::max(lo, int(total / .025))); std::vector<Vec2> q;
  for (int i = 0; i < m; ++i) {
    double u = i == m - 1 ? total : total * i / (m - 1);
    auto it = std::upper_bound(s.begin(), s.end(), u);
    if (it == s.end()) { q.push_back(p.back()); continue; }
    size_t j = it - s.begin() - 1; double t = (u - s[j]) / (s[j + 1] - s[j]);
    q.push_back(p[j] + (p[j + 1] - p[j]) * t);
  }
  return q;
}
// geometry61 Arc (a=[x,y,heading,r])
struct Arc61 {
  A4 a; int d; double angle;
  std::array<double, 2> project(Vec2 p) const {
    double c = std::cos(a[2]), s = std::sin(a[2]), r = a[3], dx = p.x - a[0], dy = p.y - a[1], u = c * dx + s * dy, v = d * (-s * dx + c * dy);
    double th = std::clamp(std::atan2(u, r - v), 0., angle), ex = r * std::sin(angle), ey = r * (1 - std::cos(angle)), tx = std::cos(angle), ty = std::sin(angle);
    double ext = std::max(0., (u - ex) * tx + (v - ey) * ty);
    double z0 = std::hypot(u - std::min(u, 0.), v), z1 = std::hypot(u - r * std::sin(th), v - r * (1 - std::cos(th))), z2 = std::hypot(u - ex - ext * tx, v - ey - ext * ty);
    if (z0 <= z1 && z0 <= z2) return {std::min(u, 0.), z0};
    if (z1 <= z2) return {r * th, z1};
    return {r * angle + ext, z2};
  }
  double loss(const std::vector<Vec2>& p, double cap) const { double sum = 0; for (auto x : p) { double d0 = std::min(cap, project(x)[1]); sum += d0 * d0; } return sum / p.size(); }
  bool verify(const std::vector<Vec2>& p, double q, double bound, double edge, int count, double span, double angle_span = 0) const {
    std::vector<double> err; int n = 0; double lo = 1e9, hi = -1e9;
    for (auto x : p) { auto z = project(x); err.push_back(z[1]); if (z[0] > edge && z[0] < a[3] * angle - edge) { ++n; lo = std::min(lo, z[0]); hi = std::max(hi, z[0]); } }
    return quant(err, .5) <= .035 && quant(err, q) <= bound && n >= count && hi - lo >= span && (hi - lo) / a[3] >= angle_span;
  }
};
}  // namespace

ArcFit fit_inner_arc(const Polyline& data, int d) {
  ArcFit r; if (data.size() < 10 || (d != 1 && d != -1)) return r;
  double len = 0; auto p = resample61(data, .38, 20, 90, len); if (p.empty()) return r;
  double step = len / (p.size() - 1), want = std::min(.18, len / 4); size_t j = 0;
  while (j + 1 < p.size() && j * step < want) ++j;
  Vec2 nearv = p[j] - p[0], farv = p.back() - p[p.size() - std::max<size_t>(5, p.size() / 4)];
  double h0 = std::atan2(nearv.y, nearv.x), hf = std::atan2(farv.y, farv.x);
  if (std::abs(h0) > .55 || d * wrap2(hf - h0) < 16 * kPi / 180) return r;
  double c = std::cos(h0), s = std::sin(h0); std::vector<Vec2> uv;
  for (auto x : p) uv.push_back({c * x.x + s * x.y, -s * x.x + c * x.y});
  std::vector<double> first; for (size_t i = 0; i < std::max<size_t>(3, p.size() / 7); ++i) first.push_back(uv[i].y);
  double y0 = quant(first, .5), a0 = std::max(-.15, uv.front().x - .45), a1 = uv.back().x + .1, best = kInf; A4 par{};
  for (int ir = 0; ir < 31; ++ir) {
    double rr = .15 + (1.35 - .15) * ir / 30.;
    for (int ia = 0; ia < 33; ++ia) {
      double a = a0 + (a1 - a0) * ia / 32., loss = 0.;
      for (auto z : uv) {
        double x = z.x - a, y = d * (z.y - y0), th = std::clamp(std::atan2(x, rr - y), 0., kPi / 2);
        double dist = std::min({std::hypot(std::max(x, 0.), y), std::hypot(x - rr * std::sin(th), y - rr * (1 - std::cos(th))), std::hypot(x - rr, std::min(y - rr, 0.)), .12});
        loss += dist * dist;
      }
      if (loss < best) { best = loss; par = {a, y0, h0, rr}; }
    }
  }
  auto model = [&](A4 z) { return Arc61{{c * z[0] - s * z[1], s * z[0] + c * z[1], z[2], z[3]}, d, kPi / 2}; };
  auto lossf = [&](A4 z) { return z[3] < .12 || z[3] > 1.65 || std::abs(wrap2(z[2] - h0)) > .30 ? 1000. : model(z).loss(p, .12); };
  double val = lossf(par); A4 steps{.065, .035, .055, .09};
  for (double scale : {1., .5, .25, .125}) for (int rep = 0; rep < 2; ++rep) for (int k = 0; k < 4; ++k) for (int sg : {-1, 1}) {
    A4 z = par; z[k] += sg * steps[k] * scale; double e = lossf(z); if (e < val) { par = z; val = e; }
  }
  auto m = model(par);
  if (!m.verify(p, .9, .075, .02, 4, .13)) return r;
  r.inner = {m.a[0], m.a[1], m.a[2], m.a[3], d, kPi / 2}; r.ok = true; return r;
}

void arc_project(const ArcModel& A, Vec2 p, double& s, double& e, double& dist) {
  double c = std::cos(A.heading), sn = std::sin(A.heading), dx = p.x - A.x, dy = p.y - A.y, r = A.radius, d = A.direction, angle = A.angle;
  double u = c * dx + sn * dy, v = d * (-sn * dx + c * dy), th = clip(std::atan2(u, r - v), 0., angle);
  double ex = r * std::sin(angle), ey = r * (1 - std::cos(angle)), tx = std::cos(angle), ty = std::sin(angle);
  double ext = std::max(0., (u - ex) * tx + (v - ey) * ty);
  double ss[] = {std::min(u, 0.), r * th, r * angle + ext};
  double qx[] = {std::min(u, 0.), r * std::sin(th), ex + ext * tx}, qy[] = {0., r * (1 - std::cos(th)), ey + ext * ty};
  int j = 0; double best = kInf;
  for (int i = 0; i < 3; i++) { double dd = std::hypot(u - qx[i], v - qy[i]); if (dd < best) { j = i; best = dd; } }
  s = ss[j]; dist = best; double beta = clip(s / r, 0., angle);
  e = d * (-std::sin(beta) * (u - qx[j]) + std::cos(beta) * (v - qy[j]));
}

// corner_track.target_arc / clearance / plan_arc
static ArcModel target_arc(const ArcModel& in, double off, double radius) {
  double shift = in.radius + off - radius, c = std::cos(in.heading), s = std::sin(in.heading); int d = in.direction;
  return {in.x + c * shift + s * d * off, in.y + s * shift - c * d * off, in.heading, radius, d, kPi / 2};
}
static void clearance(const ArcModel& inner, const ArcModel& arc, double width, double& ci, double& co) {
  double L = arc.radius * arc.angle, dmin = kInf, dmax = -kInf;
  for (int i = 0; i < 100; ++i) {
    double s = -.35 + (L + .70) * i / 99.;
    // arc.sample(s)
    double r = arc.radius, a = clip(s / r, 0., arc.angle);
    double u = r * std::sin(a) + std::min(s, 0.) + std::max(s - L, 0.) * std::cos(arc.angle);
    double v = (r * (1 - std::cos(a)) + std::max(s - L, 0.) * std::sin(arc.angle)) * arc.direction;
    double c = std::cos(arc.heading), h = std::sin(arc.heading);
    double X = arc.x + c * u - h * v, Y = arc.y + h * u + c * v, H = arc.heading + arc.direction * a;
    double co_ = std::cos(H), si = std::sin(H);
    for (double x : {-.08, 0., .31}) for (double y : {-.09, .09}) {
      double ps, e, dist; arc_project(inner, {X + x * co_ - y * si, Y + x * si + y * co_}, ps, e, dist);
      double dd = -inner.direction * e; dmin = std::min(dmin, dd); dmax = std::max(dmax, dd);
    }
  }
  ci = dmin; co = width - dmax;
}
bool plan_corner_arc(const ArcModel& inner, double width, double off, ArcModel& out, double& used) {
  double kmax = std::abs(inner.direction < 0 ? kKMin : kKMax), rmin = 1 / (kmax * .98);
  double best = kInf; bool ok = false;
  std::vector<double> offs{off}; for (double o = .19; o < .411; o += .015) offs.push_back(o);
  for (double o : offs) {
    std::vector<double> rs{std::max(rmin, inner.radius + o), rmin, rmin + .06, rmin + .12};
    std::sort(rs.begin(), rs.end()); rs.erase(std::unique(rs.begin(), rs.end()), rs.end());
    for (double rr : rs) {
      ArcModel a = target_arc(inner, o, rr); double ci, co; clearance(inner, a, width, ci, co);
      if (std::min(ci, co) >= .02) {
        double score = std::abs(o - off) + .25 * std::abs(rr - (inner.radius + o));
        if (score < best) { best = score; out = a; used = o; ok = true; }
      }
    }
  }
  return ok;
}

Polyline smooth58(const Polyline& path) {
  Polyline p = path;
  if (p.size() < 3 || !all_finite(p)) return {};
  if (p.back().x < p.front().x) std::reverse(p.begin(), p.end());
  Polyline f{p[0]}; for (size_t i = 1; i < p.size(); ++i) if (norm(p[i] - p[i - 1]) > .004) f.push_back(p[i]);
  if (f.size() < 3) return {};
  std::vector<double> s(f.size(), 0.), xs, ys; for (size_t i = 0; i < f.size(); ++i) { if (i) s[i] = s[i - 1] + norm(f[i] - f[i - 1]); xs.push_back(f[i].x); ys.push_back(f[i].y); }
  if (s.back() < .16) return {};
  Polyline q; for (double u : np_linspace(0, s.back(), std::max(6, int(s.back() / .035) + 1))) q.push_back({np_interp(u, s, xs), np_interp(u, s, ys)});
  if (q.size() < 6) return q;
  Polyline z = q;
  for (size_t i = 2; i + 2 < q.size(); ++i) z[i] = (q[i - 2] * -3 + q[i - 1] * 12 + q[i] * 17 + q[i + 1] * 12 + q[i + 2] * -3) * (1. / 35.);
  return z;
}

Polyline inner_reference(const Polyline& inner, int d, double off) {
  Polyline q = smooth58(inner);
  if (q.size() < 6 || (d != 1 && d != -1)) return {};
  Polyline o(q.size());
  for (size_t i = 0; i < q.size(); ++i) {
    Vec2 t = (i == 0) ? q[1] - q[0] : (i + 1 == q.size()) ? q[i] - q[i - 1] : (q[i + 1] - q[i - 1]) * .5;
    double n = std::max(norm(t), 1e-8); t = t * (1 / n);
    o[i] = q[i] - Vec2{-t.y, t.x} * (d * off);
  }
  return smooth58(o);
}

static Polyline ordered(const Polyline& a0) {
  Polyline a = a0; if (a.size() < 5 || !all_finite(a)) return {};
  if (a.back().x < a.front().x) std::reverse(a.begin(), a.end());
  for (size_t i = 1; i < a.size(); ++i) if (a[i].x - a[i - 1].x < -.025) return {};
  Polyline out{a[0]}; double mx = a[0].x;
  for (size_t i = 1; i < a.size(); ++i) { double nm = std::max(mx, a[i].x); if (nm - mx > .003) out.push_back(a[i]); mx = nm; }
  return out;
}
Polyline pair_center(const Polyline& left, const Polyline& right, double width) {
  Polyline a = ordered(left), b = ordered(right);
  if (std::min(a.size(), b.size()) < 5) return {};
  double lo = std::max(a[0].x, b[0].x), hi = std::min(a.back().x, b.back().x);
  if (hi - lo < .12) return {};
  std::vector<double> ax, ay, bx, by; for (auto& p : a) { ax.push_back(p.x); ay.push_back(p.y); } for (auto& p : b) { bx.push_back(p.x); by.push_back(p.y); }
  auto x = np_linspace(lo, hi, std::max(8, int((hi - lo) / .025) + 1));
  std::vector<double> mid(x.size()), l(x.size()), r(x.size());
  for (size_t i = 0; i < x.size(); ++i) { l[i] = np_interp(x[i], ax, ay); r[i] = np_interp(x[i], bx, by); mid[i] = (l[i] + r[i]) / 2; }
  std::vector<double> w(x.size());
  for (size_t i = 0; i < x.size(); ++i) {
    double g = (i == 0) ? (mid[1] - mid[0]) / (x[1] - x[0]) : (i + 1 == x.size()) ? (mid[i] - mid[i - 1]) / (x[i] - x[i - 1]) : (mid[i + 1] - mid[i - 1]) / (x[i + 1] - x[i - 1]);
    w[i] = (l[i] - r[i]) / std::sqrt(1 + g * g);
  }
  double wmin = *std::min_element(w.begin(), w.end()), wmax = *std::max_element(w.begin(), w.end());
  if (x.back() - x[0] < .24 || wmin < .27 || wmax > width + .24 || std::abs(np_median(w) - width) > .15) return {};
  Polyline out; for (size_t i = 0; i < x.size(); ++i) out.push_back({x[i], mid[i]}); return out;
}

bool path_is_straight(const Polyline& p, double max_deg) {
  if (p.size() < 6) return false;
  size_t n = p.size() / 2; Vec2 a = p[0], b = p[n], c = p.back();
  double d = std::atan2(c.y - b.y, c.x - b.x) - std::atan2(b.y - a.y, b.x - a.x);
  d = py_mod(d + kPi, 2 * kPi) - kPi;
  return std::abs(d * 180 / kPi) <= max_deg;
}

// exit_pair_evidence
Polyline exit_pair_evidence(const Polyline* L, const Polyline* R, const Polyline& path, double width, bool near) {
  if (!L || !R) return {};
  std::vector<Polyline> lines;
  for (const Polyline* q : {L, R, &path}) {
    Polyline p = *q; if (p.size() < 8 || !all_finite(p)) return {};
    std::stable_sort(p.begin(), p.end(), [](Vec2 a, Vec2 b) { return a.x < b.x; });
    Polyline u{p[0]}; for (size_t i = 1; i < p.size(); ++i) if (p[i].x != u.back().x) u.push_back(p[i]);
    if (u.size() < 6 || u.back().x - u[0].x < .30) return {};
    lines.push_back(u);
  }
  double lo = .05, hi = kInf; for (auto& p : lines) { lo = std::max(lo, p[0].x); }
  hi = lo + .55; for (auto& p : lines) hi = std::min(hi, p.back().x);
  if ((near && lo > .85) || hi - lo < .30) return {};
  auto xx = np_linspace(lo, hi, 12); std::vector<std::vector<double>> Y(3, std::vector<double>(12));
  for (int k = 0; k < 3; ++k) { std::vector<double> xs, ys; for (auto& p : lines[k]) { xs.push_back(p.x); ys.push_back(p.y); } for (int i = 0; i < 12; ++i) Y[k][i] = np_interp(xx[i], xs, ys); }
  std::vector<double> yc(12); for (int i = 0; i < 12; ++i) yc[i] = (Y[0][i] + Y[1][i]) / 2;
  double slope = np_polyfit(xx, yc, 1)[0], heading = std::atan(slope);
  if (std::abs(heading) > 35 * kPi / 180 || (near && std::abs(yc[0] - slope * lo) > .23)) return {};
  for (int i = 0; i < 12; ++i) { double nrm = (Y[0][i] - Y[1][i]) * std::cos(heading); if (nrm < width - .17 || nrm > width + .17) return {}; if (std::abs(Y[2][i] - yc[i]) > .13) return {}; }
  Polyline out; for (int i = 0; i < 12; ++i) out.push_back({xx[i], Y[2][i]}); return out;
}

void CornerTracker::reset() {
  locked_ = 0; arc_world_.reset(); inner_world_.reset(); pending_arc_.reset(); pending_inner_.reset(); good_n_ = 0;
  last_seen_ = -kInf; status_ = "idle"; exit_n_ = pair_n_ = 0; pair_ref_.clear(); refit_n_ = 0; refit_inner_.reset();
}

void CornerTracker::observe(const Polyline& pts, int d, const Pose2& fp, double odo, double t) {
  last_frame_ = t;
  if (!arc_world_) {
    if (!d) { status_ = "idle"; pending_arc_.reset(); good_n_ = 0; return; }
    auto fit = fit_inner_arc(pts, d);
    if (!fit.ok) { status_ = "no_fit"; pending_arc_.reset(); good_n_ = 0; return; }
    ArcModel arc; double used;
    if (!plan_corner_arc(fit.inner, width, offset, arc, used)) { status_ = "radius_infeasible"; pending_arc_.reset(); good_n_ = 0; return; }
    std::vector<double> on; for (auto& p : pts) { double s, e, dist; arc_project(fit.inner, p, s, e, dist); if (s > .02 && s < fit.inner.radius * fit.inner.angle - .02) on.push_back(s); }
    double span = on.size() >= 4 ? *std::max_element(on.begin(), on.end()) - *std::min_element(on.begin(), on.end()) : 0.;
    bool supported = span >= .40 && span / fit.inner.radius >= 1.15;
    ArcModel aw = arc.to_world(fp), iw = fit.inner.to_world(fp);
    bool agree = false;
    if (supported && pending_arc_ && pending_inner_ && 0 < t - pending_t_ && t - pending_t_ < .8) {
      const ArcModel &pa = *pending_arc_, &pi = *pending_inner_;
      agree = pa.direction == aw.direction && std::hypot(pa.x - aw.x, pa.y - aw.y) < .20 && std::abs(pa.radius - aw.radius) < .22 &&
              std::abs(wrap(pa.heading - aw.heading)) < .16 && std::abs(pi.radius - iw.radius) <= .09 && std::hypot(pi.x - iw.x, pi.y - iw.y) < .20 &&
              std::abs(wrap(pi.heading - iw.heading)) < .16;
    }
    good_n_ = supported ? (agree ? good_n_ + 1 : 1) : 0;
    pending_arc_ = aw; pending_t_ = t; if (supported) pending_inner_ = iw; else pending_inner_.reset();
    if (good_n_ < 2) { status_ = "confirm"; return; }
    arc_world_ = aw; inner_world_ = iw; last_seen_ = t; last_odo_ = odo; status_ = "locked"; return;
  }
  // 고정된 원호: 관측 안쪽선에 법선 방향 소폭 보정(±0.025 m/프레임)만 허용 (register_inner short_normal 규칙)
  status_ = "hold";
  if (pts.size() < 6 || norm(pts.back() - pts.front()) < .13) return;
  ArcModel in_local = inner_world_->moved(fp);
  std::vector<double> ss, es, ds;
  for (auto& p : pts) { double s, e, dist; arc_project(in_local, p, s, e, dist); ss.push_back(s); es.push_back(e); ds.push_back(dist); }
  if (np_median(ds) > .21 || quant(ds, .85) > .29) { status_ = "identity"; return; }
  if (np_median(ds) > .045 || quant(ds, .85) > .085) {
    // 같은 경계선의 재맞춤 (refit52): 2프레임 일치 시 교체
    auto fit = fit_inner_arc(pts, locked_);
    ArcModel arc; double used;
    if (fit.ok && plan_corner_arc(fit.inner, width, offset, arc, used)) {
      ArcModel iw = fit.inner.to_world(fp);
      if (refit_inner_ && 0 < t - refit_t_ && t - refit_t_ <= .65 && std::abs(refit_inner_->radius - iw.radius) <= .10 &&
          std::hypot(refit_inner_->x - iw.x, refit_inner_->y - iw.y) <= .16 && std::abs(wrap(refit_inner_->heading - iw.heading)) <= .16) {
        arc_world_ = arc.to_world(fp); inner_world_ = iw; last_seen_ = t; last_odo_ = odo; status_ = "live"; refit_inner_.reset(); return;
      }
      refit_inner_ = iw; refit_t_ = t; status_ = "refit_confirm";
    }
    return;
  }
  refit_inner_.reset();
  double shift = clip(np_median(es), -.025, .025);
  double smid = np_median(ss), beta = clip(smid / in_local.radius, 0., in_local.angle), h = in_local.heading + in_local.direction * beta;
  Vec2 nrm{-std::sin(h), std::cos(h)};
  // world 좌표에서 같은 이동
  double c = std::cos(fp.yaw), s = std::sin(fp.yaw); Vec2 nw{c * nrm.x - s * nrm.y, s * nrm.x + c * nrm.y};
  arc_world_->x += nw.x * shift; arc_world_->y += nw.y * shift; inner_world_->x += nw.x * shift; inner_world_->y += nw.y * shift;
  last_seen_ = t; last_odo_ = odo; status_ = "live";
  // 출구 판정 (3프레임)
  ArcModel a = arc_world_->moved(fp); double prog, e0, d0; arc_project(a, {0, 0}, prog, e0, d0);
  Vec2 chord = pts.back() - pts.front(); double heading = std::atan2(chord.y, chord.x), exit_h = a.heading + a.direction * a.angle;
  double L = a.radius * a.angle, Li = in_local.radius * in_local.angle;
  bool is_exit = prog > L - .13 && norm(chord) > .22 && std::abs(wrap(heading - exit_h)) < 15 * kPi / 180 &&
                 std::abs(wrap(exit_h)) < 18 * kPi / 180 && np_median(ss) > Li + .03;
  exit_n_ = is_exit ? exit_n_ + 1 : 0;
  if (exit_n_ >= 3) status_ = "exit";
}

bool CornerTracker::exit_pair(const Polyline* left, const Polyline* right, const Polyline& path, const Pose2& fp, double t) {
  if (!arc_world_) { pair_n_ = 0; return false; }
  ArcModel a = arc_world_->moved(fp); double prog, e, d; arc_project(a, {0, 0}, prog, e, d);
  if (prog < std::max(.30, .45 * a.radius * a.angle)) { pair_n_ = 0; return false; }
  Polyline ev = exit_pair_evidence(left, right, path, width);
  if (ev.empty()) { pair_n_ = 0; return false; }
  bool agree = false;
  if (!pair_ref_.empty() && 0 < t - pair_t_ && t - pair_t_ <= .75) {
    Polyline old = to_local(fp, to_world(pair_pose_, pair_ref_));
    double lo = std::max(old.front().x, ev.front().x), hi = std::min(old.back().x, ev.back().x);
    if (hi - lo >= .15) {
      std::vector<double> ox, oy, ex, ey; for (auto& p : old) { ox.push_back(p.x); oy.push_back(p.y); } for (auto& p : ev) { ex.push_back(p.x); ey.push_back(p.y); }
      double mx = 0; for (double x : np_linspace(lo, hi, 6)) mx = std::max(mx, std::abs(np_interp(x, ox, oy) - np_interp(x, ex, ey)));
      agree = mx < .10;
    }
  }
  pair_n_ = agree ? pair_n_ + 1 : 1; pair_ref_ = ev; pair_pose_ = fp; pair_t_ = t;
  return pair_n_ >= 2;
}

bool CornerTracker::arc_allowed(const Pose2& pose, double odo, double t) const {
  if (!arc_world_ || t - last_frame_ > .85) return false;
  ArcModel a = arc_world_->moved(pose); double s, e, d; arc_project(a, {0, 0}, s, e, d);
  double L = a.radius * a.angle;
  // 관측 예산: 마지막 확정 관측 시점 기준 남은 원호 + 0.22 m (corner_track.output)
  double budget = std::max(0., L + .22 - last_s_), time_budget = std::min(25., budget / .15 + 1.5);
  bool blind = t - last_seen_ > .40 || status_ == "hold";
  bool allowed = t - last_seen_ <= time_budget && odo - last_odo_ >= -.03 && odo - last_odo_ <= budget && s <= L + .22 && std::abs(e) <= .18;
  if (blind && !allowed) return false;
  if (!blind && (std::abs(e) > .20 || s > L + .35)) return false;
  return true;
}

CornerOutput CornerTracker::update(const Polyline* left_all, const Polyline* right_all, const Polyline& center, const Pose2& fp,
                                   double odo, double t, bool left_inner_ok, bool right_inner_ok) {
  CornerOutput out;
  const Polyline* left = left_inner_ok ? left_all : nullptr;
  const Polyline* right = right_inner_ok ? right_all : nullptr;
  int observed = inside_turn69(left, right);
  const Polyline* new_inner = observed > 0 ? left : observed < 0 ? right : nullptr;
  Polyline new_q = new_inner ? inner_reference(*new_inner, observed) : Polyline{};
  if (!usable_path(new_q, .50, 6)) observed = 0;
  int confirmed = evidence_.update(observed, t);
  int direction = !locked_ ? observed : ((left && right && aligned_pair69(*left, *right)) ? 0 : locked_);
  int d = locked_ ? locked_ : direction;
  // 반대 방향 안쪽선 2프레임 확인 + 원호 없음/종료 단계 -> 전환 (원호 고정 중에는 보류)
  if (locked_ && confirmed == -locked_) {
    bool arc_busy = arc_world_ && status_ != "exit";
    if (!arc_busy) { reset(); locked_ = confirmed; d = direction = confirmed; out.reason = "opposite_inside"; }
  }
  if (direction) locked_ = direction;
  const Polyline* inner = d > 0 ? left : d < 0 ? right : nullptr;
  Polyline q = inner ? inner_reference(*inner, d) : Polyline{};
  bool raw_valid = usable_path(q, .50, 6);
  if (raw_valid) {
    if (arc_world_ && arc_world_->direction != d) { int keep = locked_; reset(); locked_ = keep; }
    observe(*inner, d, fp, odo, t);
    if (arc_world_) { ArcModel a = arc_world_->moved(fp); double s, e, dd; arc_project(a, {0, 0}, s, e, dd); if (status_ == "live" || status_ == "locked") last_s_ = s; }
  } else if (d && arc_world_) last_frame_ = t;
  // 출구: 정렬된 두 경계선 2프레임 (또는 원호 없이 단순 직선 복귀)
  Polyline pc = (left_all && right_all) ? pair_center(*left_all, *right_all, width) : Polyline{};
  Polyline cen = (!pc.empty() && usable_path(pc, .5, 6)) ? smooth58(pc) : smooth58(center);
  bool pair = !pc.empty();
  bool exit_ok = false;
  if (d && arc_world_) {
    exit_ok = exit_pair(left_all, right_all, cen, fp, t);
  } else if (d && !arc_world_ && !direction && pair && path_is_straight(cen, 12.) && raw_valid && path_is_straight(q, 15.)) exit_ok = true;
  if (exit_ok) { reset(); d = 0; raw_valid = false; out.reason = "exit"; }
  bool accepts_live = !arc_world_ || status_ == "locked" || status_ == "live" || status_ == "exit";
  if (d && !accepts_live) raw_valid = false;
  out.direction = d; out.status = status_;
  if (arc_world_ && d) { out.use_arc = true; out.arc_world = *arc_world_; out.blind = !raw_valid; }
  if (d && raw_valid) { out.reference = q; out.reference_valid = usable_path(q, .50, 6); }
  else if (!d) { out.reference = cen; out.reference_valid = usable_path(cen, .50, 6); }
  return out;
}
}  // namespace tt02
