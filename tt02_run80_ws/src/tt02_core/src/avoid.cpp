#include "tt02_core/avoid.hpp"
#include "tt02_core/safety.hpp"

namespace tt02 {
namespace {
struct SD { double s, d; };
// 도로 중심선 위 (s, d) -> 차량좌표
Vec2 sd_to_xy(const Polyline& c, const std::vector<double>& cs, double s, double d) {
  size_t i = std::upper_bound(cs.begin(), cs.end(), s) - cs.begin();
  i = std::min(std::max<size_t>(i, 1), c.size() - 1);
  Vec2 a = c[i - 1], b = c[i]; double L = std::max(1e-9, cs[i] - cs[i - 1]), f = (s - cs[i - 1]) / L;
  Vec2 t = (b - a) * (1 / L), p = a + (b - a) * f;   // f 범위 밖이면 접선 연장
  return {p.x - t.y * d, p.y + t.x * d};
}
}  // namespace

bool CorridorPlanner::lane_blocked(const RoadFrame& road, const Polyline& pts, double lane_d, double s_ahead, double half_w, double* s_first) {
  if (road.center.size() < 2) return false;
  Projection v = project(road.center, {0, 0}); double sf = kInf;
  for (auto& p : pts) {
    Projection q = project(road.center, p);
    double s = q.station - v.station;
    if (s > .05 && s < s_ahead && std::abs(q.lateral - lane_d) <= half_w) sf = std::min(sf, s);
  }
  if (s_first) *s_first = sf;
  return std::isfinite(sf);
}

bool CorridorPlanner::path_blocked(const Polyline& path, const Polyline& pts, double s_ahead, double half_w, double* s_first) {
  double sf = kInf;
  if (path.size() >= 2) {
    const double s0 = project(path, {0, 0}).station;
    for (auto& p : pts) {
      Projection q = project(path, p);   // distance: 경로선(양 끝 포함)까지 최단거리 -> 경로 끝 밖 연장 판정 없음
      double s = q.station - s0;
      if (s > .05 && s < s_ahead && q.distance <= half_w) sf = std::min(sf, s);
    }
  }
  if (s_first) *s_first = sf;
  return std::isfinite(sf);
}

bool CorridorPlanner::verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed, double dist,
                             double* min_clear, std::string* why) const {
  Reference ref;
  if (!ref.build(path)) { if (why) *why = "ref"; return false; }
  std::vector<Pose2> poses;
  if (!rollout(ref, nullptr, Pose2{}, k0, std::max(.15, speed), std::min(dist, ref.end() - .05), sm, poses) || poses.size() < 2) { if (why) *why = "track_fail"; return false; }
  double clear = kInf; double sfree = SafetySupervisor::free_distance(poses, pts, fp, cfg.margin, &clear);
  double L = 0; for (size_t i = 1; i < poses.size(); ++i) L += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  if (min_clear) *min_clear = clear;
  if (sfree < L - 1e-6) { if (why) *why = "collision"; return false; }
  // 도로 경계: 차체 4모서리
  for (auto& p : poses) for (double x : {-fp.rear, fp.front}) for (double y : {-fp.half, fp.half}) {
    double c = std::cos(p.yaw), s = std::sin(p.yaw); Vec2 q{p.x + c * x - s * y, p.y + s * x + c * y};
    Projection pr = project(road.center, q);
    if (pr.lateral > road.d_left + cfg.edge_margin + .01 || pr.lateral < road.d_right - cfg.edge_margin - .01) { if (why) *why = "road_edge"; return false; }
  }
  return true;
}

AvoidPlan CorridorPlanner::plan(const RoadFrame& road, const Polyline& pts, double k0, double speed, const std::vector<Vec2>& prev, double pref_lane) const {
  AvoidPlan out; const AvoidConfig& c = cfg;
  if (road.center.size() < 2) { out.reason = "no_road"; return out; }
  std::vector<double> cs(road.center.size(), 0.);
  for (size_t i = 1; i < cs.size(); ++i) cs[i] = cs[i - 1] + norm(road.center[i] - road.center[i - 1]);
  Projection v = project(road.center, {0, 0});
  const double s0 = v.station, d0 = v.lateral, h0 = wrap(0. - v.heading);
  const double slope0 = std::tan(clip(h0, -.6, .6));
  // 장애물 -> (s,d), 계획 범위만
  std::vector<SD> ob;
  for (auto& p : pts) {
    Projection q = project(road.center, p); double s = q.station - s0;
    if (s < -fp.rear - .3 || s > c.horizon + fp.front + .3) continue;
    if (q.lateral > road.d_left + .4 || q.lateral < road.d_right - .4) continue;
    ob.push_back({s, q.lateral});
  }
  const double lo = road.d_right + fp.half + c.edge_margin, hi = road.d_left - fp.half - c.edge_margin;
  if (hi <= lo) { out.reason = "road_narrow"; return out; }
  const int ND = int((hi - lo) / c.dd) + 1, NS = int(c.horizon / c.ds) + 1;
  const int MS = int(std::floor(c.max_slope * c.ds / c.dd)), NSL = 2 * MS + 1;
  auto dval = [&](int j) { return lo + j * c.dd; };
  // 점유/여유: 차체가 (s_i, d, 기울기 m) 일 때 장애물까지 최소 횡거리 (차체 측면 기준)
  auto clearance = [&](double s, double d, double m) {
    double best = kInf, sec = std::sqrt(1 + m * m);
    for (auto& o : ob) {
      double u = o.s - s;
      if (u < -fp.rear - c.margin - c.ds * .5 || u > fp.front + c.margin + c.ds * .5) continue;
      double uc = clip(u, -fp.rear, fp.front);                  // 차체 위 가장 가까운 종위치
      double off = std::abs(o.d - (d + m * uc)) / sec - fp.half;   // 차축 기울기 반영 측면 거리
      best = std::min(best, off);
    }
    return best;
  };
  double prev_at_end = kNaN;
  auto prev_d = [&](double s) -> double {
    if (prev.size() < 2) return kNaN;
    if (s <= prev.front().x) return prev.front().y;
    for (size_t i = 1; i < prev.size(); ++i) if (prev[i].x >= s) { double f = (s - prev[i - 1].x) / std::max(1e-9, prev[i].x - prev[i - 1].x); return prev[i - 1].y + f * (prev[i].y - prev[i - 1].y); }
    return prev.back().y;
  };
  (void)prev_at_end;
  auto lane_cost = [&](double d) { double b = kInf; for (double l : road.lanes) b = std::min(b, std::abs(d - l)); return std::isfinite(b) ? b * b : 0.; };
  const double cur_lane = std::isfinite(pref_lane) ? pref_lane   // (R3.1c) 원래 차로 복귀 선호 (비용만, 점유·경계 제약은 동일)
    : [&] { double b = 0, bd = kInf; for (double l : road.lanes) if (std::abs(l - d0) < bd) { bd = std::abs(l - d0); b = l; } return b; }();
  // DP
  const double INF = 1e18; std::vector<double> cost(size_t(ND) * NSL, INF), next(size_t(ND) * NSL, INF);
  std::vector<int> back(size_t(NS) * ND * NSL, -1);
  auto idx = [&](int j, int m) { return size_t(j) * NSL + (m + MS); };
  // 초기: 현재 횡위치/기울기에서 첫 결정점 (s = ds) 으로
  int j0 = int(std::lround((d0 - lo) / c.dd)); int m0 = int(std::lround(slope0 * c.ds / c.dd));
  m0 = std::max(-MS, std::min(MS, m0));
  if (j0 < 0 || j0 >= ND) { out.reason = "vehicle_outside_corridor"; return out; }
  cost[idx(j0, m0)] = 0;
  for (int i = 1; i < NS; ++i) {
    std::fill(next.begin(), next.end(), INF);
    double s = i * c.ds; bool terminal = i >= NS - 2;
    for (int j = 0; j < ND; ++j) for (int m = -MS; m <= MS; ++m) {
      double cur = cost[idx(j, m)]; if (cur >= INF) continue;
      for (int dm = -c.max_dslope_cells; dm <= c.max_dslope_cells; ++dm) {
        int m2 = m + dm; if (m2 < -MS || m2 > MS) continue;
        if (terminal && m2 != 0) continue;
        int j2 = j + m2; if (j2 < 0 || j2 >= ND) continue;
        double d = dval(j2), slope = m2 * c.dd / c.ds;
        double cl = std::min(clearance(s, d, slope), clearance(s - c.ds * .5, .5 * (d + dval(j)), slope));
        if (cl < c.margin) continue;
        double st = cur + c.w_lane * lane_cost(d) + c.w_stay * (d - cur_lane) * (d - cur_lane) + c.w_slope * slope * slope + c.w_curv * dm * dm * .05;
        if (cl < c.margin + c.soft) st += c.w_soft * (c.margin + c.soft - cl) * (c.margin + c.soft - cl);
        double pd = prev_d(s); if (std::isfinite(pd)) st += c.w_prev * (d - pd) * (d - pd);
        if (i == NS - 1) st += c.w_end * lane_cost(d);
        if (st < next[idx(j2, m2)]) { next[idx(j2, m2)] = st; back[(size_t(i) * ND + j2) * NSL + (m2 + MS)] = int(idx(j, m)); }
      }
    }
    cost.swap(next);
  }
  double best = INF; size_t bi = 0;
  for (size_t k = 0; k < cost.size(); ++k) if (cost[k] < best) { best = cost[k]; bi = k; }
  if (best >= INF) { out.reason = "no_corridor"; return out; }
  // 역추적
  std::vector<double> D(NS); size_t k = bi;
  for (int i = NS - 1; i >= 1; --i) { D[i] = dval(int(k / NSL)); k = size_t(back[(size_t(i) * ND + k / NSL) * NSL + k % NSL]); }
  D[0] = d0;
  // 결정점 -> 3차 Hermite (기울기: 중앙차분, 시작은 현재 기울기, 끝은 0) -> 0.025 m 샘플
  std::vector<double> S(NS), M(NS);
  for (int i = 0; i < NS; ++i) S[i] = i * c.ds;
  for (int i = 1; i < NS - 1; ++i) M[i] = (D[i + 1] - D[i - 1]) / (2 * c.ds);
  M[0] = slope0; M[NS - 1] = 0; M[NS - 2] = 0;
  Polyline path; out.s.clear(); out.d.clear();
  for (int i = 0; i + 1 < NS; ++i) {
    int n = int(c.ds / .025);
    for (int q = 0; q < n; ++q) {
      double t = double(q) / n, h00 = 2 * t * t * t - 3 * t * t + 1, h10 = t * t * t - 2 * t * t + t, h01 = -2 * t * t * t + 3 * t * t, h11 = t * t * t - t * t;
      double d = h00 * D[i] + h10 * c.ds * M[i] + h01 * D[i + 1] + h11 * c.ds * M[i + 1];
      double s = S[i] + t * c.ds;
      path.push_back(sd_to_xy(road.center, cs, s0 + s, d)); out.s.push_back(s); out.d.push_back(d);
    }
  }
  for (double u = 0; u <= c.tail + 1e-9; u += .025) { path.push_back(sd_to_xy(road.center, cs, s0 + S.back() + u, D.back())); out.s.push_back(S.back() + u); out.d.push_back(D.back()); }
  path.front() = {0, 0};   // 후륜축 원점에서 시작 (D[0]=d0 이므로 동일점, 수치오차 제거)
  out.path = path; out.cost = best;
  { double b = kInf; for (size_t l = 0; l < road.lanes.size(); ++l) if (std::abs(road.lanes[l] - D.back()) < b) { b = std::abs(road.lanes[l] - D.back()); out.lane = int(l); } }
  std::string why;
  if (!verify(road, path, pts, k0, speed, length(path) - c.tail * .5, &out.min_clear, &why)) { out.reason = "verify_" + why; return out; }
  out.ok = true; out.reason = "ok"; return out;
}
}  // namespace tt02
