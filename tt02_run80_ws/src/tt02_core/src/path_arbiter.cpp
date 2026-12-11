#include "tt02_core/path_arbiter.hpp"
#include "tt02_core/g2_join.hpp"
#include "tt02_core/tracking.hpp"

namespace tt02 {
namespace {
double track_k(const Polyline& local, double v) {   // 현재 자세에서의 조향명령 곡률 (실제 추종 법칙)
  Reference r; TrackCmd tc;
  if (!r.build(local) || !geometric_track(r, v, Pose2{}, nullptr, tc)) return kNaN;
  return tc.k;
}
}  // namespace

ArbiterResult PathArbiter::decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur, const std::optional<ActivePath>& cand,
                                  const PathMission* provider) {
  ArbiterResult r; r.next = cur;
  auto approve = [&](ActivePath p, const char* how) { r.next = std::move(p); r.next.seq = ++seq_; r.ok = r.approved = true; r.how = how; return r; };
  if (!cand || path_ahead(*cand, c.pose) < .40) {
    if (provider) { r.ok = provider->keep(c, plan, r.next); r.how = r.ok ? "keep" : "none"; }
    else { r.ok = plan.path == PathRequest::Parking || plan.path == PathRequest::None; r.how = "open_loop"; }   // 개루프 조향 / 정지
    return r;
  }
  const bool same = provider && cur.source == cand->source && !cur.arc && !cand->arc && cur.world.size() > 5 &&
                    c.t - cur.stamp >= 0 && c.t - cur.stamp <= cfg.equiv_age && std::abs(c.odo - cur.odo) <= cfg.equiv_m;
  if (!same) return approve(*cand, "new");
  Polyline lo = to_local(c.pose, cur.world), ln = to_local(c.pose, cand->world);
  Overlap ov;
  if (!path_overlap(lo, ln, ov, 0., cfg.near_x) || ov.x.back() - ov.x.front() < cfg.overlap_min) return approve(*cand, "new");
  double diff = 0; for (size_t i = 0; i < ov.x.size(); ++i) diff = std::max(diff, std::abs(ov.ya[i] - ov.yb[i]));
  // a) 동등 후보: 기존 경로가 새 후보만큼 앞을 덮고, 미션 검증을 통과하면 유지
  const double end_o = lo.empty() ? 0 : lo.back().x, end_n = ln.empty() ? 0 : ln.back().x;
  if (diff <= cfg.equiv_tol && end_o >= std::min(end_n, cfg.near_x) - .05 && path_ahead(cur, c.pose) >= .40 && provider->verify(c, plan, lo)) {
    r.ok = true; r.how = "equivalent_kept"; return r;
  }
  // b) 같은 통로 G2 연결
  if (diff > cfg.corridor_tol || diff < .025 || !provider->blend_ok(c, plan, cur)) return approve(*cand, "new");
  const double v = clip(std::max(c.speed, plan.v_cap), .10, 1.0);
  const double k_cur = track_k(lo, v), k_new = track_k(ln, v);
  if (!std::isfinite(k_cur) || !std::isfinite(k_new) || std::abs(k_new - k_cur) < cfg.blend_dk) return approve(*cand, "new");
  for (const Polyline& q : g2_candidates(lo, ln, v, cfg.k_rate, nullptr, nullptr, 3)) {
    double kq = track_k(q, v);
    if (!std::isfinite(kq) || std::abs(kq - k_cur) + cfg.blend_gain >= std::abs(k_new - k_cur)) continue;   // 실익 없음
    Overlap a; double far = 0;   // 연결 경로가 새 경로 통로에 속하는지 (근거리 이후 공통구간)
    if (!path_overlap(q, ln, a)) continue;
    for (size_t i = 0; i < a.x.size(); ++i) far = std::max(far, std::abs(a.ya[i] - a.yb[i]));
    if (far > cfg.corridor_tol || !provider->verify(c, plan, q)) continue;
    ActivePath p = *cand; p.world = to_world(c.pose, q);
    return approve(std::move(p), "g2_bridge");
  }
  return approve(*cand, "new");
}
}  // namespace tt02
