#include "tt02_core/tracking.hpp"

namespace tt02 {
namespace {
constexpr double LOW = kKMin, HIGH = kKMax;
double wrap_arc(double x) { double a = std::fmod(x + kPi, 2 * kPi); return (a < 0 ? a + 2 * kPi : a) - kPi; }
double interp(double x, const double* xp, const double* yp, int n) {
  if (x <= xp[0]) return yp[0];
  if (x >= xp[n - 1]) return yp[n - 1];
  int i = int(std::upper_bound(xp, xp + n, x) - xp) - 1;
  return yp[i] + (x - xp[i]) * ((yp[i + 1] - yp[i]) / (xp[i + 1] - xp[i]));
}
// Run60 arc_cmd 원문 이식 (수치 동일)
int arc_cmd(const ArcModel& A, double speed, double x, double y, double yaw, TrackCmd& o) {
  double ax = A.x, ay = A.y, heading = A.heading, r = A.radius, d = A.direction, angle = A.angle;
  if (!(r > 0)) return 0;
  double c = std::cos(heading), sn = std::sin(heading), dx = x - ax, dy = y - ay;
  double u = c * dx + sn * dy, v = d * (-sn * dx + c * dy), th = clip(std::atan2(u, r - v), 0., angle);
  double ex = r * std::sin(angle), ey = r * (1 - std::cos(angle)), tx = std::cos(angle), ty = std::sin(angle);
  double ext = std::max(0., (u - ex) * tx + (v - ey) * ty);
  double ss[] = {std::min(u, 0.), r * th, r * angle + ext};
  double qx[] = {std::min(u, 0.), r * std::sin(th), ex + ext * tx}, qy[] = {0., r * (1 - std::cos(th)), ey + ext * ty};
  int j = 0; double best = kInf;
  for (int i = 0; i < 3; i++) { double dd = std::hypot(u - qx[i], v - qy[i]); if (dd < best) { j = i; best = dd; } }
  double station = ss[j], beta = clip(station / r, 0., angle), head = wrap_arc(heading - yaw + d * beta);
  double e = d * (-std::sin(beta) * (u - qx[j]) + std::cos(beta) * (v - qy[j]));
  double lead = clip(.29 + .60 * std::max(0., speed), .35, .48), enter = clip((station + lead) / .34, 0., 1.);
  double exit_lead = clip(.04 + .45 * std::max(0., speed), .06, .20);
  double leave = clip((r * angle - station - exit_lead * .65) / .09, 0., 1.);
  double ff = d / r * std::min(enter, leave), fb = clip(-2.4 * e + 2 * head, -.42, .42);
  double strength = clip((std::abs(ff) - .70) / .20, 0., 1.) * clip((-d * head - .12) / .12, 0., 1.) * clip((.10 - d * e) / .05, 0., 1.);
  if (fb * d < 0) fb = d * std::max(d * fb, -(.42 - .24 * strength));
  double inward = d * e;
  if (inward > .12) fb = d * std::min(d * fb, -std::min(std::abs(ff) + .20, .42 + 4 * (inward - .12)));
  o.k = clip(ff + fb, LOW, HIGH); o.ff = ff; o.e = -e; o.herr = head; o.lead = lead; o.mode = 2;
  return 2;
}
double tangent_at(const Reference& r, double s) {
  double lo = std::max(0., s - .10), hi = std::min(r.s[r.n() - 1], s + .10);
  if (hi - lo < .07) return interp(s, r.mid.data(), r.h.data(), r.n() - 1);
  return std::atan2(r.coord(hi, 1) - r.coord(lo, 1), r.coord(hi, 0) - r.coord(lo, 0));
}
}  // namespace

Polyline ArcModel::sample(double s0, double s1, double step) const {
  Polyline out;
  for (double s = s0; s <= s1 + 1e-9; s += step) {
    double r = radius, a = clip(s / r, 0., angle), L = r * angle;
    double u = r * std::sin(a) + std::min(s, 0.) + std::max(s - L, 0.) * std::cos(angle);
    double v = r * (1 - std::cos(a)) + std::max(s - L, 0.) * std::sin(angle);
    v *= direction;
    double c = std::cos(heading), h = std::sin(heading);
    out.push_back({x + c * u - h * v, y + h * u + c * v});
  }
  return out;
}

bool Reference::build(const Polyline& pts) {
  p = pts; int n = int(p.size());
  vx.assign(std::max(0, n - 1), 0); vy = vx; lens = vx; h = vx; mid = vx; k = vx; s.assign(n, 0.);
  if (n < 5) return false;
  double prev = 0., corr = 0.;
  for (int i = 0; i < n - 1; ++i) {
    double dx = p[i + 1].x - p[i].x, dy = p[i + 1].y - p[i].y;
    vx[i] = dx; vy[i] = dy; lens[i] = std::sqrt(dx * dx + dy * dy);
    if (!std::isfinite(lens[i]) || lens[i] < 1e-5) return false;
    s[i + 1] = s[i] + lens[i]; mid[i] = (s[i] + s[i + 1]) * .5;
    double hh = std::atan2(dy, dx);
    if (i) { double d = hh - prev; double w = std::fmod(d + kPi, 2 * kPi); if (w < 0) w += 2 * kPi; w -= kPi; if (w == -kPi && d > 0) w = kPi; if (std::abs(d) >= kPi) corr += w - d; }
    prev = hh; h[i] = hh + corr;
  }
  if (s[n - 1] < .20) return false;
  k[0] = (h[1] - h[0]) / (mid[1] - mid[0]);
  for (int i = 1; i < n - 2; ++i) { double a = mid[i] - mid[i - 1], b = mid[i + 1] - mid[i]; k[i] = -b / (a * (a + b)) * h[i - 1] + (b - a) / (a * b) * h[i] + a / (b * (a + b)) * h[i + 1]; }
  k[n - 2] = (h[n - 2] - h[n - 3]) / (mid[n - 2] - mid[n - 3]);
  return true;
}

double Reference::coord(double u, int axis) const {
  auto get = [&](int i) { return axis ? p[i].y : p[i].x; };
  int n_ = n();
  if (u <= s[0]) return get(0);
  if (u >= s[n_ - 1]) return get(n_ - 1);
  int i = int(std::upper_bound(s.begin(), s.end(), u) - s.begin()) - 1;
  return get(i) + (u - s[i]) * (get(i + 1) - get(i)) / lens[i];
}

// Run73 geometric_track 원문 이식 (분기·게인 동일)
int geometric_track(const Reference& r, double speed, const Pose2& pose, const ArcModel* arc, TrackCmd& out) {
  const double x = pose.x, y = pose.y, yaw = pose.yaw;
  if (arc && arc->valid()) return arc_cmd(*arc, speed, x, y, yaw, out);
  int n = r.n();
  if (n < 5) return 0;
  double best = 1e20, station = 0, px = 0, py = 0, f0 = 0; int nearest = 0;
  for (int j = 0; j < n - 1; j++) {
    if (r.lens[j] < 1e-5) return 0;
    double dx = x - r.p[j].x, dy = y - r.p[j].y, vx = r.vx[j], vy = r.vy[j];
    double f = clip((dx * vx + dy * vy) / (r.lens[j] * r.lens[j]), 0., 1.);
    double qx = r.p[j].x + f * vx, qy = r.p[j].y + f * vy, dd = (qx - x)*(qx - x) + (qy - y)*(qy - y);
    if (dd < best) { best = dd; station = r.s[j] + f * r.lens[j]; px = qx; py = qy; nearest = j; f0 = f; }
  }
  best = std::sqrt(best);
  if (nearest == 0 && f0 < 1e-7) {
    double along = ((x - r.p[0].x) * r.vx[0] + (y - r.p[0].y) * r.vy[0]) / r.lens[0];
    if (along < -.75) return 0;
    station = std::min(0., along); px = r.p[0].x + station * r.vx[0] / r.lens[0]; py = r.p[0].y + station * r.vy[0] / r.lens[0];
    best = std::hypot(px - x, py - y);
  }
  if (best > .45 || r.s[n - 1] - std::max(0., station) < .10) return 0;
  const double s0 = std::max(0., station), end = r.s[n - 1];
  double tangent = tangent_at(r, s0), err = wrap(tangent - yaw);
  if (r.lattice) {
    // A primitive already contains actuator lag. Preview only the servo delay,
    // not the long lane fit which would cut across successive reversals.
    const double lead = clip(speed * .15, .02, .08);
    const double at = std::min(s0 + lead, end - .05);
    const double ff = interp(at, r.mid.data(), r.k.data(), n - 1);
    const double e = -(px - x) * std::sin(tangent) + (py - y) * std::cos(tangent);
    if (std::abs(err) > 1.25) return 0;
    out = {clip(ff + 4 * e + 3 * err, LOW, HIGH), ff, e, err, lead, 6};
    return 6;
  }
  double u0 = s0, u1 = std::min(end, s0 + .65), cx = 0, cy = 0, tx = 0, ty = 0;
  if (u1 - u0 > .30) {
    for (int i = 0; i < 12; i++) { double u = u0 + (u1 - u0) * i / 11., dx = r.coord(u, 0), dy = r.coord(u, 1); cx += dx; cy += dy; tx += (u - (u0 + u1) / 2) * dx; ty += (u - (u0 + u1) / 2) * dy; }
    cx /= 12; cy /= 12; double hh = std::atan2(ty, tx), res = 0;
    for (int i = 0; i < 12; i++) { double u = u0 + (u1 - u0) * i / 11.; res = std::max(res, std::abs(-(r.coord(u, 0) - cx) * std::sin(hh) + (r.coord(u, 1) - cy) * std::cos(hh))); }
    if (res < .014 && std::abs(wrap(tangent_at(r, u1) - tangent_at(r, u0))) < .16) {
      err = wrap(hh - yaw); if (std::abs(err) > 1.25) return 0;
      double e = -(cx - x) * std::sin(hh) + (cy - y) * std::cos(hh);
      out.k = clip(1.8 * e + 2.4 * err, -.85, .85); out.ff = 0.; out.e = e; out.herr = err;
      out.lead = std::min(1.05, .65 + .8 * std::max(0., speed)); out.mode = 1; return 1;
    }
  }
  if (std::abs(err) > 1.25) return 0;
  double e = -(px - x) * std::sin(tangent) + (py - y) * std::cos(tangent);
  double lead = clip(.22 + .40 * std::max(0., speed), .24, .44);
  double center = std::max(0., station) + lead;
  double lo = std::max(0., center - .13), hi = std::min(end, center + .13);
  double ff = hi - lo > .055 ? clip(wrap(tangent_at(r, hi) - tangent_at(r, lo)) / (hi - lo), LOW, HIGH) : 0.;
  ff *= clip((.75 + std::min(0., station)) / .30, 0., 1.);
  double shape = clip(std::abs(ff) / .65 + std::abs(err) / .70 + std::abs(e) / .30, 0., 1.);
  double fb = (1.8 + 1.2 * shape) * e + (2.4 + .4 * shape) * err;
  out.k = clip(ff + clip(fb, -1.05, 1.05), LOW, HIGH); out.ff = ff; out.e = e; out.herr = err; out.lead = lead; out.mode = 5;
  return 5;
}

double path_speed_cap(const Reference& g, double cmd_k, double cruise, double lat_accel, double decel, double delay, double k_rate) {
  if (g.n() < 5) return 0.;
  double end = g.end(); int m = std::max(5, int(end / .06) + 1);
  std::vector<double> grid(m), kk(m);
  for (int i = 0; i < m; ++i) grid[i] = end * i / (m - 1);
  auto tangent = [&](double u) {
    double lo = std::max(0., u - .10), hi = std::min(end, u + .10);
    if (hi - lo < .07) return interp(u, g.mid.data(), g.h.data(), g.n() - 1);
    return std::atan2(g.coord(hi, 1) - g.coord(lo, 1), g.coord(hi, 0) - g.coord(lo, 0));
  };
  double start = norm(g.p[0]);
  double cap = std::min(cruise, std::sqrt(lat_accel / std::max(std::abs(cmd_k), 1e-6)));
  for (int i = 0; i < m; ++i) {
    double lo = std::max(0., grid[i] - .13), hi = std::min(end, grid[i] + .13);
    double da = tangent(hi) - tangent(lo);
    kk[i] = std::atan2(std::sin(da), std::cos(da)) / std::max(hi - lo, .055);
    double ahead = std::max(0., start + grid[i] - cruise * delay);
    double vc = std::min(cruise, std::sqrt(lat_accel / std::max(std::abs(kk[i]), 1e-6)));
    cap = std::min(cap, std::sqrt(vc * vc + 2 * decel * ahead));
  }
  if (k_rate > 0)
    for (int i = 1; i < m; ++i) {
      double rate = std::abs(clip(kk[i], LOW, HIGH) - clip(kk[i - 1], LOW, HIGH)) / (grid[i] - grid[i - 1]);
      double vr = std::min(cruise, k_rate / std::max(rate, 1e-6));
      double ahead = std::max(0., start + grid[i] - cruise * delay);
      cap = std::min(cap, std::sqrt(vr * vr + 2 * decel * ahead));
    }
  return cap;
}

bool rollout(const Reference& r, const ArcModel* arc, Pose2 p, double k, double speed, double dist,
             const SteerModel& sm, std::vector<Pose2>& poses, double dt, double target) {
  poses.clear(); poses.push_back(p);
  double v = std::max(speed, .05);
  double traveled = 0;
  TrackCmd c;
  if (!(dt > 0) || !std::isfinite(dist)) return false;
  while (traveled + 1e-9 < dist) {
    if (std::isfinite(target)) v += clip(std::max(.05, target) - v, -.6 * dt, .4 * dt);
    traveled += v * dt;
    if (!geometric_track(r, v, p, arc, c)) return false;
    k = sm.response(k, c.k, dt);
    kinematic_step(p, k, v, dt);
    poses.push_back(p);
  }
  return true;
}
}  // namespace tt02
