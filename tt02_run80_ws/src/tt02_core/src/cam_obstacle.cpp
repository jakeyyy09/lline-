#include "tt02_core/cam_obstacle.hpp"
#include <algorithm>
#include <cmath>

namespace tt02 {
void CamObstacleTracker::observe(const std::vector<Detection>& dets, const Pose2& cam_pose, double t) {
  if (!cfg.enable) return;
  struct M { Vec2 w; double err; };
  std::vector<M> ms;
  for (const auto& d : dets) {
    if (d.cls != "obstacle" || d.conf < cfg.conf || !std::isfinite(d.x) || !std::isfinite(d.y)) continue;
    if (d.x < cfg.x_min || d.x > cfg.x_max || std::abs(d.y) > cfg.y_max) continue;
    ms.push_back({cam_pose.to_world({d.x, d.y}), cfg.err0 + cfg.err_k * std::hypot(d.x, d.y)});
  }
  // 전역 최근접 연결 (거리 짧은 쌍부터): 가까운 두 물체의 검출이 한 추적으로 섞이지 않도록. 문턱 = gate + 위치오차/2
  struct P { double d; size_t i, j; };
  std::vector<P> pr;
  for (size_t i = 0; i < ms.size(); ++i) for (size_t j = 0; j < tr_.size(); ++j) {
    const double dist = std::hypot(tr_[j].w.x - ms[i].w.x, tr_[j].w.y - ms[i].w.y);
    if (dist <= cfg.gate + .5 * std::max(ms[i].err, tr_[j].err)) pr.push_back({dist, i, j});
  }
  std::sort(pr.begin(), pr.end(), [](const P& a, const P& b) { return a.d < b.d; });
  std::vector<char> mu(ms.size(), 0), tu(tr_.size(), 0);
  for (auto& q : pr) {
    if (mu[q.i] || tu[q.j]) continue;
    mu[q.i] = tu[q.j] = 1; CamObsTrack& k = tr_[q.j]; const M& m = ms[q.i];
    k.hits = t - k.last_cam <= cfg.hit_gap_s ? k.hits + 1 : 1;
    if (t - k.last_lidar > cfg.lidar_hold_s) {   // LiDAR 실측 중이면 그 위치 유지
      const double a = .3; k.w = {k.w.x + a * (m.w.x - k.w.x), k.w.y + a * (m.w.y - k.w.y)}; k.err = m.err;
    }
    k.last_cam = std::max(k.last_cam, t);
  }
  for (size_t i = 0; i < ms.size(); ++i) if (!mu[i]) { CamObsTrack n; n.w = ms[i].w; n.err = ms[i].err; n.hits = 1; n.last_cam = t; tr_.push_back(n); }
}

int CamObstacleTracker::update(const Pose2& P, double t, const Polyline& pts, Polyline* out_block, Polyline* out_plan, const RoadFrame* road) {
  if (!cfg.enable) { tr_.clear(); return 0; }
  // 같은 물체의 중복 카메라 추적 병합 (검출 잡음으로 생긴 추적): gate 이내면 연속 검출 수가 많은 쪽으로
  for (size_t i = 0; i < tr_.size(); ++i) for (size_t j = i + 1; j < tr_.size();) {
    if (std::hypot(tr_[i].w.x - tr_[j].w.x, tr_[i].w.y - tr_[j].w.y) > cfg.gate) { ++j; continue; }
    CamObsTrack& a = tr_[i]; const CamObsTrack b = tr_[j];
    if (b.hits > a.hits) { a.w = b.w; a.err = b.err; a.hits = b.hits; }
    a.last_cam = std::max(a.last_cam, b.last_cam); a.last_lidar = std::max(a.last_lidar, b.last_lidar);
    tr_.erase(tr_.begin() + long(j));
  }
  // LiDAR 군집 (스캔 순서 연속 간격 > link 분할)
  std::vector<std::pair<size_t, size_t>> cls;
  if (!tr_.empty() && !pts.empty()) {
    size_t s0 = 0;
    for (size_t i = 1; i <= pts.size(); ++i)
      if (i == pts.size() || std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y) > link) { cls.push_back({s0, i}); s0 = i; }
  }
  // LiDAR 실측 연결 후보: 군집 중심이 추적의 시선 방향 직사각 추정 영역(거리 = 깊이 + 위치오차 + lidar_r, 횡 = 반폭 + 위치오차) 안이거나,
  // 군집의 점이 공칭 영역(위치오차 없이 거리 = 깊이 + lidar_r, 횡 = 반폭) 안 (근접 시 측면이 보여 중심이 벗어나도 같은 물체로 연결)
  // 가까운 쌍부터 1:1 연결 -> 위치를 군집의 최근접 점으로 갱신, 가상 점 생성 안 함
  struct Pr { double d; size_t i, j; Vec2 q; };
  std::vector<Pr> pr;
  for (size_t i = 0; i < tr_.size(); ++i) {
    const CamObsTrack& k = tr_[i]; const Vec2 c = P.to_local(k.w); const double r = std::hypot(c.x, c.y);
    const Vec2 u = r > 1e-6 ? Vec2{c.x / r, c.y / r} : Vec2{1, 0};
    for (size_t j = 0; j < cls.size(); ++j) {
      auto inside = [&](Vec2 q, double e) {
        const Vec2 v{q.x - c.x, q.y - c.y}; const double along = v.x * u.x + v.y * u.y, perp = std::abs(v.x * u.y - v.y * u.x);
        return along >= -(e + cfg.lidar_r) && along <= cfg.depth + e + cfg.lidar_r && perp <= cfg.half_w + e;
      };
      double bd = 1e18, sx = 0, sy = 0; Vec2 bq{0, 0}; bool pin = false;
      for (size_t m = cls[j].first; m < cls[j].second; ++m) {
        sx += pts[m].x; sy += pts[m].y; pin = pin || inside(pts[m], 0);
        const double dd = std::hypot(pts[m].x - c.x, pts[m].y - c.y); if (dd < bd) { bd = dd; bq = pts[m]; }
      }
      const double nm = double(cls[j].second - cls[j].first);
      if (pin || inside({sx / nm, sy / nm}, k.err)) pr.push_back({bd, i, j, bq});
    }
  }
  std::sort(pr.begin(), pr.end(), [](const Pr& a, const Pr& b) { return a.d < b.d; });
  std::vector<char> tu(tr_.size(), 0), cu(cls.size(), 0);
  for (auto& q : pr) {
    if (tu[q.i] || cu[q.j]) continue;
    tu[q.i] = cu[q.j] = 1; CamObsTrack& k = tr_[q.i]; k.w = P.to_world(q.q); k.err = cfg.err0; k.last_lidar = t;
  }
  int n = 0; std::vector<CamObsTrack> keep;
  for (auto k : tr_) {
    Vec2 c = P.to_local(k.w);
    if (c.x < -fp.rear) continue;                                              // 지나감 (후륜축 뒤 차체 끝)
    const double r = std::hypot(c.x, c.y);
    const Vec2 u = r > 1e-6 ? Vec2{c.x / r, c.y / r} : Vec2{1, 0};
    if (std::max(k.last_cam, k.last_lidar) < t - cfg.mem_s) continue;          // 만료
    keep.push_back(k);
    if (k.hits < cfg.min_hits || t - k.last_lidar <= cfg.lidar_hold_s) continue;
    if (road && road->center.size() > 1) {   // 추정 중심이 주행 가능 경계 밖: 도로 밖 물체 (근접 시 LiDAR 가 판단). 실차 223520 도로 좌측 밖 물체
      const Vec2 m{c.x + u.x * cfg.depth / 2, c.y + u.y * cfg.depth / 2};
      const double dc = project(road->center, m).lateral;
      if (dc > road->d_left || dc < road->d_right) continue;
    }
    ++n;   // 확정 + LiDAR 미관측: 가상 점유 = 시선 방향 직사각형(앞면 기준 깊이 depth, 반폭 half_w) + 위치오차 e 둘레 점 (간격 ≤ .05 m)
    auto rect = [&](Polyline* out, double e) {
      if (!out) return;
      const Vec2 nv{-u.y, u.x};
      auto add = [&](double a, double p) {   // a: 시선 방향(앞면 0), p: 횡. 차체 안 점은 제외 (위치오차로 자차와 겹친 경우)
        const Vec2 q{c.x + u.x * a + nv.x * p, c.y + u.y * a + nv.y * p};
        if (q.x > -fp.rear && q.x < fp.front && std::abs(q.y) < fp.half) return;
        out->push_back(q);
      };
      const double a0 = -e, a1 = cfg.depth + e, hw = cfg.half_w + e;
      const int na = std::max(1, int(std::ceil((a1 - a0) / .05))), np = std::max(1, int(std::ceil(2 * hw / .05)));
      for (int i = 0; i <= np; ++i) { double p = -hw + 2 * hw * i / np; add(a0, p); add(a1, p); }
      for (int i = 1; i < na; ++i) { double a = a0 + (a1 - a0) * i / na; add(a, -hw); add(a, hw); }
    };
    rect(out_block, k.err); rect(out_plan, cfg.plan_err_ratio * k.err);
  }
  tr_.swap(keep);
  return n;
}
}  // namespace tt02
