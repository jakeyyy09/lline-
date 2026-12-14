// LanePathExtractor (lane_logic.py) C++ 이식. 함수·분기 순서를 원본과 맞춤.
#include <numeric>
#include <opencv2/imgproc.hpp>
#include "tt02_core/lane.hpp"
#include "tt02_core/numeric.hpp"

namespace tt02 {
namespace {
// r62_samples: 행·열 방향 연속구간 중심 (길이 <= maxlen) -> (u,v)
std::vector<Vec2> r62_samples(const cv::Mat& a, int step, int maxlen) {
  std::vector<Vec2> out; int h = a.rows, w = a.cols;
  for (int axis = 0; axis < 2; axis++) {
    int rows = axis ? w : h, cols = axis ? h : w;
    for (int r = 0; r < rows; r += step) {
      int c = 0;
      auto on = [&](int j) { return axis ? a.at<uchar>(j, r) != 0 : a.at<uchar>(r, j) != 0; };
      while (c < cols) {
        if (!on(c)) { ++c; continue; }
        int lo = c; while (c < cols && on(c)) ++c;
        if (c - lo <= maxlen) { double mid = (lo + c - 1) * .5; out.push_back(axis ? Vec2{double(r), mid} : Vec2{mid, double(r)}); }
      }
    }
  }
  return out;
}
// r62_chain
Polyline r62_chain(const Polyline& p, double link, bool directional) {
  int n = int(p.size()); if (n <= 0) return {};
  auto far = [&](int a) { int b = 0; double best = -1; for (int i = 0; i < n; i++) { double d = norm(p[i] - p[a]); if (d > best) { best = d; b = i; } } return b; };
  int a = far(0), b = far(a), cur = norm(p[a]) <= norm(p[b]) ? a : b;
  std::vector<int> order{cur}; std::vector<unsigned char> used(n); used[cur] = 1;
  while (int(order.size()) < n) {
    Vec2 tangent{}; bool has = false;
    if (directional && order.size() >= 4) {
      int lo = std::max(0, int(order.size()) - 12);
      for (int j = int(order.size()) - 2; j >= lo; --j) { Vec2 d = p[cur] - p[order[j]]; double l = norm(d); if (l >= .035) { tangent = d * (1 / l); has = true; break; } }
    }
    int j = -1; double best = kInf;
    for (int i = 0; i < n; i++) {
      if (used[i]) continue;
      Vec2 d = p[i] - p[cur];
      double l = norm(d);
      if (has && l > .012 && dot(d, tangent) < -.55 * l) continue;
      if (l < best) {
        best = l; j = i;
      }
    }
    if (j < 0 || best > link) break;
    used[j] = 1; order.push_back(j); cur = j;
  }
  Polyline out; for (int i : order) out.push_back(p[i]); return out;
}
Polyline smooth_arc(const Polyline& poly, double win_m, double step) {
  int n = int(poly.size()), h = std::max(1, int(std::nearbyint(win_m / step / 2)));
  std::vector<Vec2> c(n + 1); c[0] = {0, 0};
  for (int i = 0; i < n; ++i) c[i + 1] = c[i] + poly[i];
  Polyline out(n);
  for (int i = 0; i < n; ++i) { int lo = std::max(0, i - h), hi = std::min(n, i + h + 1); out[i] = (c[hi] - c[lo]) * (1. / (hi - lo)); }
  return out;
}
double wiggle(const Polyline& poly, double win_m, double step) {
  Polyline s = smooth_arc(poly, win_m, step); int n = int(poly.size()), k = n / 6;
  std::vector<double> d; for (int i = k; i < n - k; ++i) d.push_back(norm(poly[i] - s[i]));
  return np_percentile(d, 80);
}
bool straighten_zigzag(const Polyline& poly, double step, Polyline& out) {
  if (poly.size() < 8) return false;
  std::vector<double> x, y; for (auto& p : poly) { x.push_back(p.x); y.push_back(p.y); }
  double xmin = *std::min_element(x.begin(), x.end()), xmax = *std::max_element(x.begin(), x.end());
  if (xmax - xmin < .25) return false;
  auto edges = np_arange(xmin, xmax + .06, .06);
  std::vector<double> mx, my;
  for (size_t e = 0; e + 1 < edges.size(); ++e) {
    std::vector<double> bx, by;
    for (size_t i = 0; i < x.size(); ++i) if (x[i] >= edges[e] && x[i] < edges[e + 1]) { bx.push_back(x[i]); by.push_back(y[i]); }
    if (!bx.empty()) { mx.push_back(np_median(bx)); my.push_back(np_median(by)); }
  }
  if (mx.size() < 5) return false;
  auto ab = np_polyfit(mx, my, 1); double a = ab[0], b = ab[1];
  std::vector<double> res(x.size()), absr(x.size());
  for (size_t i = 0; i < x.size(); ++i) { res[i] = y[i] - (a * x[i] + b); absr[i] = std::abs(res[i]); }
  if (std::abs(a) > 1.2 || np_percentile(absr, 90) > .10) return false;
  std::vector<size_t> order(x.size()); std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](size_t i, size_t j) { return x[i] < x[j]; });
  std::vector<int> signs; for (size_t i : order) if (std::abs(res[i]) > .012) signs.push_back(res[i] > 0 ? 1 : -1);
  int changes = 0; for (size_t i = 1; i < signs.size(); ++i) if (signs[i] != signs[i - 1]) ++changes;
  if (changes < 3) return false;
  out.clear(); for (double xs : np_arange(xmin, xmax + 1e-8, step)) out.push_back({xs, a * xs + b});
  return true;
}
std::vector<Vec2> tangents(const Polyline& poly, int k = 3) {
  int n = int(poly.size()); std::vector<Vec2> t(n);
  for (int i = 0; i < n; ++i) { Vec2 d = poly[std::min(i + k, n - 1)] - poly[std::max(i - k, 0)]; double l = norm(d); if (l < 1e-9) l = 1.; t[i] = d * (1 / l); }
  return t;
}
void line_side(const Polyline& poly, int& side, double& dist) {
  int k = std::min(3, int(poly.size()) - 1); Vec2 p = poly[0], t = poly[k] - poly[0]; double n = norm(t);
  if (n < 1e-9) { side = p.y >= 0 ? 1 : -1; dist = std::abs(p.y); return; }
  t = t * (1 / n);
  if (t.x > .7 && p.x < .65) { side = p.y >= 0 ? 1 : -1; dist = std::abs(p.y); return; }
  double s = t.x * (-p.y) - t.y * (-p.x);
  side = s < 0 ? 1 : -1; dist = std::abs(s);
}
double corner_heading(const Polyline* poly) {
  if (!poly || poly->size() < 8) return 0.;
  Polyline z = lane_resample(*poly, .025); if (z.size() < 8) return 0.;
  auto t = tangents(z, 3); std::vector<double> a; for (auto& v : t) a.push_back(std::atan2(v.y, v.x));
  double lim = 110 * kPi / 180; size_t nn = std::max<size_t>(3, a.size() / 3);
  std::vector<double> near, far;
  for (size_t i = 0; i < std::min(nn, a.size()); ++i) if (std::abs(a[i]) < lim) near.push_back(a[i]);
  for (size_t i = a.size() / 2; i < a.size(); ++i) if (std::abs(a[i]) < lim) far.push_back(a[i]);
  if (near.size() < 2 || far.size() < 3) return 0.;
  double a0 = np_median(near), a1 = np_median(far), change = a1 - a0;
  return std::abs(a1) >= std::abs(change) ? a1 : change;
}
double observed_corner_turn(const Polyline* left, const Polyline* right) {
  double l = corner_heading(left), r = corner_heading(right);
  bool hl = l > 0, hr = r < 0;
  if (hl || hr) {
    if (hl && hr) { if (std::abs(l) != std::abs(r)) return std::abs(l) > std::abs(r) ? l : r; return std::max(l, r); }
    return hl ? l : r;
  }
  return std::abs(l) >= std::abs(r) ? l : r;
}
double fit_radius(const Polyline& poly) {
  if (poly.size() < 5) return kInf;
  Vec2 ch = poly.back() - poly.front(); double n = norm(ch); if (n < .15) return kInf;
  double c = ch.x / n, s = ch.y / n; std::vector<double> xr, yr;
  for (auto& p : poly) { Vec2 d = p - poly.front(); xr.push_back(d.x * c + d.y * s); yr.push_back(-d.x * s + d.y * c); }
  double c2 = np_polyfit(xr, yr, 2)[0];
  return std::abs(c2) > 1e-6 ? 1. / std::abs(2 * c2) : kInf;
}
Polyline average(const Polyline& pa, const Polyline& pb) {
  auto mono = [](const Polyline& p) { for (size_t i = 1; i < p.size(); ++i) if (p[i].x - p[i - 1].x <= 0) return false; return true; };
  if (!mono(pa) || !mono(pb)) return pa.size() >= pb.size() ? pa : pb;
  double lo = std::max(pa[0].x, pb[0].x), hi = std::min(pa.back().x, pb.back().x);
  if (hi - lo < .05) return pa.size() >= pb.size() ? pa : pb;
  std::vector<double> ax, ay, bx, by; for (auto& p : pa) { ax.push_back(p.x); ay.push_back(p.y); } for (auto& p : pb) { bx.push_back(p.x); by.push_back(p.y); }
  Polyline out; for (double x : np_arange(lo, hi, .02)) out.push_back({x, .5 * (np_interp(x, ax, ay) + np_interp(x, bx, by))});
  const Polyline& longer = pa.back().x >= pb.back().x ? pa : pb;
  for (auto& p : longer) if (p.x > hi) out.push_back(p);
  return out;
}
}  // namespace

cv::Mat raster_lane_mask(const cv::Mat& a, int h, int w) {
  cv::Mat out;
  if (a.rows == h && a.cols == w) { cv::compare(a, 0, out, cv::CMP_GT); return out; }
  int mh = a.rows, mw = a.cols; double gain = std::min(double(mh) / h, double(mw) / w);
  double pad_w = (mw - w * gain) / 2, pad_h = (mh - h * gain) / 2;
  int x0 = int(std::nearbyint(pad_w - .1)), x1 = mw - int(std::nearbyint(pad_w + .1));
  int y0 = int(std::nearbyint(pad_h - .1)), y1 = mh - int(std::nearbyint(pad_h + .1));
  cv::Mat r; cv::resize(a(cv::Range(y0, y1), cv::Range(x0, x1)), r, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
  cv::compare(r, 0, out, cv::CMP_GT); return out;
}

static cv::Mat split_thin_bridge(const cv::Mat& mask, int min_area, int kernel_px = 7) {
  cv::Mat binary = mask > 0; binary /= 255;
  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(kernel_px, kernel_px));
  cv::Mat labels, stats, cent; int n = cv::connectedComponentsWithStats(binary, labels, stats, cent, 8, CV_32S);
  cv::Mat cleaned = binary.clone();
  for (int i = 1; i < n; ++i) {
    int x = stats.at<int>(i, 0), y = stats.at<int>(i, 1), w = stats.at<int>(i, 2), h = stats.at<int>(i, 3), area = stats.at<int>(i, 4);
    if (area < 2 * min_area) continue;
    cv::Rect R(x, y, w, h); cv::Mat part = labels(R) == i; part /= 255;
    cv::Mat opened; cv::morphologyEx(part, opened, cv::MORPH_OPEN, kernel);
    cv::Mat lab, st, ce; int cnt = cv::connectedComponentsWithStats(opened, lab, st, ce, 8, CV_32S);
    std::vector<int> ids; for (int j = 1; j < cnt; ++j) if (st.at<int>(j, 4) >= min_area) ids.push_back(j);
    if (ids.size() >= 2) {
      cv::Mat roi = cleaned(R); roi.setTo(0, part > 0);
      for (int j : ids) roi.setTo(1, lab == j);
    }
  }
  return cleaned;
}

int LaneExtractor::yellow(const Polyline& poly) const {
  if (ymask_.empty()) return -1;
  int h = ymask_.rows, w = ymask_.cols, on = 0;
  if (poly.empty()) return 0;
  for (auto& p : poly) {
    Vec2 uv = G.vehicle_to_px(p.x, p.y);
    int u = std::clamp(int(std::nearbyint(uv.x)), 0, w - 1), v = std::clamp(int(std::nearbyint(uv.y)), 0, h - 1);
    if (ymask_.at<uchar>(v, u) > 0) ++on;
  }
  return double(on) / poly.size() >= .5 ? 1 : 0;
}

std::vector<LaneLine> LaneExtractor::component_lines(const cv::Mat& mask, bool clean, int ox, int oy) {
  cv::Mat binm = mask > 0;
  cv::Mat lab, stats, cent; int n = cv::connectedComponentsWithStats(binm, lab, stats, cent, 8, CV_32S);
  int step = std::max(1, int(P.row_step * .6));
  std::vector<LaneLine> lines;
  for (int i = 1; i < n; ++i) {
    if (stats.at<int>(i, 4) < P.min_area_px) continue;
    int x0 = stats.at<int>(i, 0), y0 = stats.at<int>(i, 1), w = stats.at<int>(i, 2), h = stats.at<int>(i, 3);
    cv::Mat sub = lab(cv::Rect(x0, y0, w, h)) == i;
    auto uv = r62_samples(sub, step, int(P.max_line_m * G.px_per_m));
    if (int(uv.size()) < P.min_points) continue;
    Polyline pts; for (auto& q : uv) pts.push_back(G.px_to_vehicle(q.x + x0 + ox, q.y + y0 + oy));
    Polyline poly = r62_chain(pts, P.link_m, clean);
    if (int(poly.size()) < P.min_points) continue;
    poly = lane_resample(poly, P.step_m);
    double len = length(poly);
    if (len < P.min_line_m) continue;
    LaneLine L; L.xy = poly; L.raw = poly;
    if (len >= P.zig_min_m && wiggle(poly, P.zig_win_m, P.step_m) >= P.zig_wiggle_m) {
      Polyline fit;
      if (straighten_zigzag(poly, P.step_m, fit)) { L.xy = fit; L.zig = true; ++n_zig_; }
    }
    lines.push_back(L);
  }
  return lines;
}

std::vector<LaneLine> LaneExtractor::lines(const std::vector<cv::Mat>& instances, bool clean) {
  std::vector<LaneLine> out;
  for (auto& inst : instances) {
    cv::Rect R = cv::boundingRect(inst);
    if (R.width == 0 || R.height == 0) continue;
    cv::Mat roi = inst(R);
    cv::Mat part = clean ? split_thin_bridge(roi, P.min_area_px) : roi;
    auto L = component_lines(part, clean, R.x, R.y);
    out.insert(out.end(), L.begin(), L.end());
  }
  return merge(std::move(out));
}

std::vector<LaneLine> LaneExtractor::merge(std::vector<LaneLine> lines) {
  if (lines.size() < 2) return lines;
  std::stable_sort(lines.begin(), lines.end(), [](const LaneLine& a, const LaneLine& b) { return norm(a.xy[0]) < norm(b.xy[0]); });
  std::vector<int> yel; for (auto& l : lines) yel.push_back(yellow(l.kxy()));
  std::vector<bool> used(lines.size(), false); std::vector<LaneLine> out;
  double dash_cos = std::cos(P.dash_deg * kPi / 180);
  for (size_t i = 0; i < lines.size(); ++i) {
    if (used[i]) continue;
    used[i] = true; LaneLine cur = lines[i];
    while (true) {
      int k = std::min(8, int(cur.xy.size()) - 1);
      Vec2 da = cur.xy.back() - cur.xy[cur.xy.size() - 1 - k]; double dal = norm(da); bool da_ok = dal > 1e-9; if (da_ok) da = da * (1 / dal);
      int best = -1; double bg = P.dash_gap_m;
      for (size_t j = 0; j < lines.size(); ++j) {
        if (used[j] || !da_ok || yel[j] != yel[i]) continue;
        const Polyline& b = lines[j].xy;
        Vec2 db = b[std::min<size_t>(8, b.size() - 1)] - b[0]; double dbl = norm(db);
        Vec2 c = b[0] - cur.xy.back(); double g = norm(c);
        if (dbl <= 1e-9 || g > bg || dot(da, db * (1 / dbl)) < dash_cos) continue;
        if (dot(da, c) <= 0 || std::abs(da.x * c.y - da.y * c.x) > P.dash_lat_m) continue;
        best = int(j); bg = g;
      }
      if (best < 0) break;
      used[best] = true;
      Polyline v = cur.xy; v.insert(v.end(), lines[best].xy.begin(), lines[best].xy.end());
      cur.xy = lane_resample(v, P.step_m); cur.raw = cur.xy; cur.zig = false;
      ++n_dash_;
    }
    out.push_back(cur);
  }
  return out;
}

int LaneExtractor::track_side(const Polyline& p) const {
  int best = 0; double bd = .12;  // track_m
  for (int s = 0; s < 2; ++s) {
    if (!prev_[s].valid) continue;
    const Polyline& q = prev_[s].poly; std::vector<double> d;
    for (auto& a : p) { double m = kInf; for (auto& b : q) m = std::min(m, norm(a - b)); d.push_back(m); }
    double med = np_median(d);
    if (med < bd) { best = s == 0 ? 1 : -1; bd = med; }
  }
  return best;
}

void LaneExtractor::pick(const std::vector<LaneLine>& lines, bool near_first, int& li, int& ri) {
  li = ri = -1; std::pair<int, double> dl{2, kInf}, dr{2, kInf};
  for (size_t i = 0; i < lines.size(); ++i) {
    const Polyline& p = lines[i].xy; int side; double d; line_side(p, side, d);
    Polyline near; if (near_first) { for (auto& q : p) if (q.x <= G.x_min + .30) near.push_back(q); } else near = p;
    int ts = track_side(near.size() >= 3 ? near : p);
    if (ts && !(ts != side && d > .06 && p[0].x < .65)) side = ts;
    std::pair<int, double> score{near.size() >= 3 ? 0 : 1, d};
    if (side > 0 && score < dl) { li = int(i); dl = score; }
    else if (side < 0 && score < dr) { ri = int(i); dr = score; }
  }
  for (int s = 0; s < 2; ++s) {
    int idx = s == 0 ? li : ri;
    if (idx >= 0) { prev_[s].poly = lines[idx].xy; prev_[s].age = 0; prev_[s].valid = true; }
    else if (prev_[s].valid) { if (++prev_[s].age > 5) prev_[s].valid = false; }
  }
}

// A parallel curve folds where its tangent reverses relative to the paint.
// Trim the two overlapping arms at their intersection, not at the first
// reversed sample. Never bridge missing paint or an open hairpin.
Polyline unfold_offset(const Polyline& line, double d) {
  if (line.size() < 8 || !all_finite(line)) return {};
  auto t = tangents(line);
  Polyline q;
  size_t fold = 0;
  for (size_t i = 0; i < line.size(); ++i) {
    q.push_back(line[i] + Vec2{-t[i].y, t[i].x} * d);
    if (!i) continue;
    if (norm(line[i]-line[i-1]) > .06) return {};
    if (!fold && dot(q[i]-q[i-1], line[i]-line[i-1]) < 0) fold = i;
  }
  if (!fold) return {};
  for (size_t i = fold-1; i > 0; --i) {
    Vec2 a = q[i-1], u = q[i]-a;
    for (size_t j = fold; j+1 < q.size(); ++j) {
      Vec2 v = q[j+1]-q[j];
      double den = cross(u,v);
      if (std::abs(den) < 1e-9 || dot(u,v) <= 0) continue;
      double s = cross(q[j]-a,v)/den, r = cross(q[j]-a,u)/den;
      if (s < 0 || s > 1 || r < 0 || r > 1) continue;
      Polyline out(q.begin(),q.begin()+i);
      out.push_back(a+u*s);
      out.insert(out.end(),q.begin()+j+1,q.end());
      out = clean_path_prefix(lane_resample(out,.02));
      if (usable_path(out,.65,8)) return out;
    }
  }
  return {};
}

Polyline LaneExtractor::offset(const Polyline& poly, int side, double dist, bool explicit_dist) const {
  auto t = tangents(poly); Polyline out(poly.size());
  for (size_t i = 0; i < poly.size(); ++i) out[i] = poly[i] + Vec2{-t[i].y, t[i].x} * (side * dist);
  if (out.size() > 2) {
    std::vector<size_t> jump; for (size_t i = 0; i + 1 < out.size(); ++i) if (norm(out[i + 1] - out[i]) > 3 * P.step_m) jump.push_back(i);
    if (!jump.empty()) {
      std::vector<Polyline> parts; size_t s0 = 0;
      for (size_t j : jump) { parts.emplace_back(out.begin() + s0, out.begin() + j + 1); s0 = j + 1; }
      parts.emplace_back(out.begin() + s0, out.end());
      if (phase_ == "corner" && cdir_ && side == -cdir_ && explicit_dist) out = parts[0];
      else {
        const Polyline* pick = nullptr; for (auto& q : parts) if (q.size() >= 8) { pick = &q; break; }
        if (!pick) { pick = &parts[0]; for (auto& q : parts) if (q.size() > pick->size()) pick = &q; }
        out = *pick;
      }
    }
  }
  return out;
}

double LaneExtractor::curv(const Polyline& line, int d, double dr) const {
  if (d == 0 || line.size() < 3) return 0.;
  size_t a = line.size() / 3, b = line.size() >= 2 ? line.size() - 2 : 0;
  if (b <= a || b - a < 8 || heading_change(line) * d <= 0) return 0.;
  Polyline far(line.begin() + a, line.begin() + b);
  double r = fit_radius(far) + dr;
  return (P.ff_r_min <= r && r <= P.ff_r_max) ? d / r : 0.;
}

void LaneExtractor::ff(const LaneLine& line, int d, double dr, LaneResult& r) const {
  if (line.zig) return;
  const Polyline& L = line.xy; size_t cut = L.size();
  for (size_t i = 0; i < L.size(); ++i) if (L[i].x > P.ff_x_max) { cut = i; break; }
  Polyline near(L.begin(), L.begin() + cut);
  r.curv_ff = curv(near, d, dr); r.curv_ahead = curv(L, d, dr);
}

Polyline LaneExtractor::road_reference(const LaneLine* left, const LaneLine* right) const {
  if (!left && !right) return {};
  Polyline pl, pr, q;
  if (left) pl = offset(left->xy, -1, P.lane_width / 2, false);
  if (right) pr = offset(right->xy, 1, P.lane_width / 2, false);
  if (left && right) {
    const Polyline &L = left->xy, &R = right->xy;
    double lo = std::max(L[0].x, R[0].x), hi = std::min(L.back().x, R.back().x);
    auto mono = [](const Polyline& p) { for (size_t i = 1; i < p.size(); ++i) if (p[i].x - p[i - 1].x <= 0) return false; return true; };
    if (hi - lo < .15 || !mono(L) || !mono(R)) return {};
    std::vector<double> lx, ly, rx, ry; for (auto& p : L) { lx.push_back(p.x); ly.push_back(p.y); } for (auto& p : R) { rx.push_back(p.x); ry.push_back(p.y); }
    std::vector<double> width; for (double x : np_linspace(lo, hi, 12)) width.push_back(np_interp(x, lx, ly) - np_interp(x, rx, ry));
    double med = np_median(width);
    if (!(.70 * P.lane_width <= med && med <= 1.30 * P.lane_width)) return {};
    q = average(pl, pr);
  } else q = left ? pl : pr;
  q = clean_path_prefix(q);
  if (!usable_path(q, .70, 8)) return {};
  Polyline out; for (auto& p : q) if (p.x > 0.) out.push_back(p);
  return out;
}

bool LaneExtractor::force_exit(int direction, int suppress_frames) {
  if (direction && cdir_ && direction != cdir_) return false;
  cdir_ = chold_ = clear_frames_ = 0; phase_ = "straight"; turn69_.reset();
  suppress_n_ = suppress_frames; suppress_dir_ = direction ? direction : suppress_dir_;
  return true;
}

void LaneExtractor::corner_preview(const LaneLine* left, const LaneLine* right, bool enabled, double now, LaneResult& r) {
  r.legacy_curve = 0; r.legacy_x = -1; r.corner_turn = 0;
  if (!enabled) { turn69_.reset(); cdir_ = chold_ = clear_frames_ = 0; phase_ = "straight"; return; }
  std::vector<const Polyline*> ls; if (left) ls.push_back(&left->xy); if (right) ls.push_back(&right->xy);
  double turn = observed_corner_turn(left ? &left->xy : nullptr, right ? &right->xy : nullptr);
  double crad = P.corner_deg * kPi / 180;
  if (std::abs(turn) < crad && !ls.empty()) {
    double best = 0; bool first = true;
    for (auto* z : ls) { double h = heading_change(*z); if (first || std::abs(h) > std::abs(best)) { best = h; first = false; } }
    turn = best;
  }
  auto bend = [](const Polyline& z) {
    if (z.size() < 5) return 0.;
    int n = std::max(2, int(z.size()) / 3); Vec2 a = z[n] - z[0], b = z.back() - z[z.size() - 1 - n];
    return py_mod(std::atan2(b.y, b.x) - std::atan2(a.y, a.x) + kPi, 2 * kPi) - kPi;
  };
  if (!cdir_ && ls.size() == 2 && std::abs(bend(*ls[0])) < 8 * kPi / 180 && std::abs(bend(*ls[1])) < 8 * kPi / 180) turn = 0.;
  const Polyline* yl = (left && yellow(left->kxy()) != 0) ? &left->xy : nullptr;
  const Polyline* yr = (right && yellow(right->kxy()) != 0) ? &right->xy : nullptr;
  int observed69 = inside_turn69(yl, yr);
  int confirmed69 = turn69_.update(observed69, now);
  if (cdir_ && confirmed69 == -cdir_) {
    cdir_ = confirmed69; chold_ = P.corner_hold; clear_frames_ = 0; phase_ = "approach"; suppress_n_ = 0;
    turn = confirmed69 * std::max(crad, turn * confirmed69 > 0 ? std::abs(turn) : crad);
  }
  if (std::abs(turn) > 105 * kPi / 180 || (cdir_ && turn * cdir_ < 0 && std::abs(turn) > crad)) turn = 0.;
  r.corner_turn = turn;
  bool aligned = !ls.empty();
  for (auto* z : ls) {
    const Polyline& p = *z;
    if (!(p.size() >= 8 && norm(p.back() - p.front()) > .30 && std::abs(heading_change(p)) < 9 * kPi / 180 &&
          std::abs(std::atan2(p.back().y - p.front().y, p.back().x - p.front().x)) < 12 * kPi / 180)) aligned = false;
  }
  if (cdir_ && ls.size() == 1) {
    const LaneLine* inner = cdir_ > 0 ? left : right;
    aligned = aligned && inner && yellow(inner->xy) != 0;
  }
  clear_frames_ = aligned ? clear_frames_ + 1 : 0;
  if (clear_frames_ >= (ls.size() == 2 ? 5 : 8)) { cdir_ = chold_ = 0; phase_ = "straight"; return; }
  if (suppress_n_ > 0) {
    suppress_n_--;
    if (!cdir_ && turn * suppress_dir_ > 0) { turn = 0.; r.corner_turn = 0.; }
  }
  if (std::abs(turn) >= crad && (!cdir_ || turn * cdir_ > 0)) { cdir_ = turn > 0 ? 1 : -1; chold_ = P.corner_hold; }
  else if (cdir_ && phase_ != "corner") { if (--chold_ <= 0) cdir_ = 0; }
  int d = cdir_;
  if (!d) { phase_ = "straight"; return; }
  const LaneLine* inner = d > 0 ? left : right; const LaneLine* outer = d > 0 ? right : left;
  double dist = P.inner_offset_m;
  for (int pass = 0; pass < 2; ++pass) {
    const LaneLine* line = pass ? outer : inner; double off = pass ? -std::max(P.outer_offset_m, P.lane_width / 2) : dist;
    if (!line || line->xy.size() < 8) continue;
    Polyline z = lane_resample(line->xy, .035); auto k = path_curvatures(z);
    std::vector<double> sel; int first = -1;
    for (size_t i = 0; i < k.size(); ++i) { double s = d * k[i]; if (s > .18 && s < 6.) { sel.push_back(s); if (first < 0) first = int(i); } }
    if (sel.size() < 3) continue;
    double value = std::min(.98, 1. / std::max(.1, 1. / np_percentile(sel, 75) + off));
    double x = norm(z[std::min<size_t>(z.size() - 1, size_t(first) + 3)]);
    if (value > std::abs(r.legacy_curve)) { r.legacy_curve = d * value; r.legacy_x = x; }
  }
  if (phase_ != "corner") phase_ = r.legacy_x > P.ff_x_max ? "approach" : "corner";
}

LaneResult LaneExtractor::extract(const std::vector<cv::Mat>& instances_in, const cv::Mat& ymask, const std::string& mode,
                                  double now, bool geometry_only) {
  LaneResult r; ymask_ = ymask; n_zig_ = n_dash_ = 0;
  bool clean = mode == "center";
  std::vector<cv::Mat> instances = instances_in;
  if (!clean && instances.size() > 1) {  // 원본: center 외 모드는 합친 마스크 1개
    cv::Mat u = cv::Mat::zeros(instances[0].size(), CV_8U); for (auto& m : instances) cv::bitwise_or(u, m, u);
    instances = {u};
  }
  auto ls = lines(instances, clean);
  if (clean && !ymask.empty())
    for (auto& z : ls) r.observed.push_back({yellow(z.kxy()) == 1 ? 'Y' : 'D', z.kxy()});
  int li, ri; pick(ls, clean, li, ri);
  const LaneLine* left = li >= 0 ? &ls[li] : nullptr; const LaneLine* right = ri >= 0 ? &ls[ri] : nullptr;
  if (left) { r.left = *left; r.has_left = true; }
  if (right) { r.right = *right; r.has_right = true; }
  bool multi = clean && !ymask.empty() && ((left && yellow(left->kxy()) == 0) || (right && yellow(right->kxy()) == 0));
  r.multi_lane = multi;
  bool sel_zig = (left && left->zig) || (right && right->zig);
  bool locked = cdir_ && phase_ == "corner";
  bool enabled = !geometry_only && clean && P.inner_follow && (locked || (!multi && !sel_zig));
  corner_preview(left, right, enabled, now, r);
  if (geometry_only) locked = false;
  if (locked && (multi || sel_zig) && left && right) {
    bool aligned = true;
    for (const LaneLine* z : {left, right}) {
      const Polyline& p = z->xy;
      if (!(p.size() >= 8 && norm(p.back() - p.front()) > .30 && std::abs(heading_change(p)) < 12 * kPi / 180 &&
            std::abs(std::atan2(p.back().y - p.front().y, p.back().x - p.front().x)) < 15 * kPi / 180)) aligned = false;
    }
    if (aligned && clear_frames_ >= 3) { cdir_ = chold_ = 0; phase_ = "straight"; enabled = false; }
  }
  r.n_zig = n_zig_; r.n_dash = n_dash_; r.cdir = cdir_; r.phase = phase_;
  if (clean) r.road_reference = road_reference(left, right);
  if (!left && !right) { if (phase_ == "corner") r.info = "inner_lost"; return r; }
  int d = enabled ? cdir_ : 0;
  bool active = d && phase_ == "corner";
  Polyline pl, pr; bool hl = false, hr = false;
  if (left && !active) { pl = offset(left->xy, -1, P.lane_width / 2, false); hl = true; }
  if (right && !active) { pr = offset(right->xy, 1, P.lane_width / 2, false); hr = true; }
  Polyline path; bool have = false;
  if (mode == "left") { if (hl) { path = pl; have = true; } else if (hr) { path = pr; have = true; } }
  else if (mode == "right") { if (hr) { path = pr; have = true; } else if (hl) { path = pl; have = true; } }
  else {
    const LaneLine* inner = d > 0 ? left : right;
    if (active) {
      if (inner && yellow(inner->xy) != 0) {
        Polyline cand = offset(inner->xy, -d, P.inner_offset_m, true); size_t n_in = cand.size();
        cand = clean_path_prefix(cand);
        if (usable_path(cand, .55, 6)) {
          path = cand; have = true;
          const LaneLine* outer = d > 0 ? right : left;
          r.info = outer ? (d > 0 ? "inL" : "inR") : (d > 0 ? "Li" : "Ri");
          if (path.size() == n_in) ff(*inner, d, P.inner_offset_m, r);
        }
      }
      if (!have) { r.info = "inner_lost"; return r; }
    } else if (hl && hr) {
      path = average(pl, pr); have = true; r.info = "C"; if (phase_ == "approach") r.curv_ff = 0.;
    } else {
      path = hl ? pl : pr; have = true; r.info = hl ? "L" : "R"; if (phase_ == "approach") r.curv_ff = 0.;
    }
    if (multi && !active) {
      r.curv_ff = 0.; auto k = path_curvatures(path);
      if (!k.empty()) { size_t im = 0; for (size_t i = 1; i < k.size(); ++i) if (std::abs(k[i]) > std::abs(k[im])) im = i; r.curv_ahead = clip(k[im], -1., 1.); }
    }
  }
  if (!have || int(path.size()) < P.min_points) { r.path.clear(); return r; }
  if (clean) {  // 후륜축 뒤 구간을 넘어 잇지 않음: x>0 인 첫 연속 구간
    Polyline run; bool started = false;
    for (size_t i = 0; i < path.size(); ++i) {
      bool pos = path[i].x > 0.;
      if (i && pos != (path[i - 1].x > 0.)) { if (started) break; run.clear(); }
      if (pos) { run.push_back(path[i]); started = true; }
      else if (started) break;
    }
    path = run;
  } else { Polyline q; for (auto& p : path) if (p.x > 0.) q.push_back(p); path = q; }
  if (int(path.size()) < P.min_points) { r.path.clear(); return r; }
  if (clean && !(enabled && cdir_ && phase_ == "corner")) {
    size_t nb = path.size(); path = clean_path_prefix(path); if (path.size() < nb) r.curv_ff = 0.;
  }
  if (clean && !usable_path(path, active ? .55 : .65, active ? 6 : 8)) {
    r.info = active ? "inner_lost" : "reject_shape"; r.curv_ff = r.curv_ahead = 0.; r.path.clear(); return r;
  }
  if (length(path) < P.ff_min_len_m) r.curv_ff = 0.;
  r.path = path; r.cdir = cdir_; r.phase = phase_;
  return r;
}

double detect_stop_line(const cv::Mat& gray, const Polyline* left, const Polyline* right, const cv::Mat& valid,
                        const BevGeometry& g, double lane_width, int white_thresh, double band_m, double min_fill, int min_rows,
                        double max_thick_m) {
  int h = gray.rows, w = gray.cols;
  auto at = [&](const Polyline* line) {
    std::vector<double> out(h, kNaN);
    if (!line || line->size() < 3 || !all_finite(*line)) return out;
    Polyline p = *line; std::stable_sort(p.begin(), p.end(), [](Vec2 a, Vec2 b) { return a.x < b.x; });
    std::vector<double> xs, ys; for (auto& q : p) { xs.push_back(q.x); ys.push_back(q.y); }
    for (int v = 0; v < h; ++v) out[v] = np_interp_nan(g.x_max - v / g.px_per_m, xs, ys);
    return out;
  };
  auto l = at(left), r = at(right);
  std::vector<double> l0 = l;
  for (int v = 0; v < h; ++v) { if (!std::isfinite(l[v])) l[v] = r[v] + lane_width; }
  for (int v = 0; v < h; ++v) { if (!std::isfinite(r[v])) r[v] = l0[v] - lane_width; }
  std::vector<char> hit(h, 0);
  for (int v = 0; v < h; ++v) {
    double wd = l[v] - r[v];
    if (!std::isfinite(wd) || wd < .25 || wd > .85) continue;
    double mid = (l[v] + r[v]) / 2, lo = std::max(r[v] + .025, mid - band_m), hi = std::min(l[v] - .025, mid + band_m);
    int count = 0, seen = 0, white = 0;
    const uchar* gr = gray.ptr<uchar>(v); const uchar* vm = valid.empty() ? nullptr : valid.ptr<uchar>(v);
    // y = y_max - u/ppm in [lo,hi]  <=> u in [(y_max-hi)ppm, (y_max-lo)ppm]
    int u0 = std::max(0, int(std::ceil((g.y_max - hi) * g.px_per_m - 1e-9))), u1 = std::min(w - 1, int(std::floor((g.y_max - lo) * g.px_per_m + 1e-9)));
    for (int u = u0; u <= u1; ++u) {
      double y = g.y_max - u / g.px_per_m; if (y < lo || y > hi) continue;
      ++count; if (vm && !vm[u]) continue; ++seen; if (gr[u] >= white_thresh) ++white;
    }
    hit[v] = count >= .22 * g.px_per_m && seen >= .90 * count && white >= min_fill * std::max(seen, 1);
  }
  int max_rows = std::max(min_rows, int(std::nearbyint(max_thick_m * g.px_per_m))), run = 0;
  for (int v = h - 1; v >= -1; --v) {
    if (v >= 0 && hit[v]) { ++run; continue; }
    if (min_rows <= run && run <= max_rows && v + run < h - 1) return g.x_max - (v + run) / g.px_per_m;
    run = 0;
  }
  return kNaN;
}
}  // namespace tt02
