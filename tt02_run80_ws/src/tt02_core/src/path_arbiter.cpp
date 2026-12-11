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
// 추종 가능성·조향 전환: 현재 적용 곡률에서 실제 추종 법칙 + 조향 응답 + 운동학 rollout.
// 경로 이탈이 시작 횡오차 + dev 를 넘지 않아야 함 (곡률 한계 초과·급격한 조향 전환이면 이탈이 커짐)
bool trackable(const Polyline& local, double v, double k0, double dist, double dev, double* worst) {
  Reference r; if (!r.build(local)) return false;
  std::vector<Pose2> poses; const double L = std::min(dist, r.end() - .10);
  if (L < .20 || !rollout(r, nullptr, Pose2{}, k0, v, L, SteerModel{}, poses) || poses.size() < 2) return false;
  const double e0 = std::abs(project(local, {0, 0}).lateral); double w = 0;
  for (auto& p : poses) w = std::max(w, std::abs(project(local, {p.x, p.y}).lateral) - e0);
  if (worst) *worst = w;
  return w <= dev;
}
}  // namespace

ArbiterResult PathArbiter::decide(const PlanContext& c, const MissionPlan& plan, const ActivePath& cur, const std::optional<ActivePath>& cand,
                                  const PathMission* provider) {
  ArbiterResult r; r.next = cur;
  auto approve = [&](ActivePath p, const char* how) { r.next = std::move(p); r.next.seq = ++seq_; r.ok = r.approved = true; r.how = how; return r; };
  const double v = clip(std::max(c.speed, plan.v_cap), .10, 1.0);
  // 신규 경로 승인 전 검증: 미션 안전 검증(장애물·경계) + 추종 가능성·조향 전환. 원호(코너)는 LaneFollow 원호 규칙으로 승인
  auto valid_new = [&](const ActivePath& p) {
    if (p.arc) return true;
    Polyline l = to_local(c.pose, p.world);
    if (provider && !provider->verify(c, plan, l)) { r.reject = "verify"; return false; }
    if (!trackable(l, v, c.k, cfg.track_check_m, cfg.track_dev, &r.dev)) { r.reject = "track"; return false; }
    return true;
  };
  // 신규 후보가 검증 실패: 기존 경로가 미션 유지 조건을 만족하면 유지, 아니면 경로 없음 (정지)
  auto approve_checked = [&](const ActivePath& p, const char* how) {
    if (valid_new(p)) return approve(p, how);
    r.next = cur;
    r.ok = provider && cur.world.size() > 1 && provider->keep(c, plan, r.next) && provider->verify(c, plan, to_local(c.pose, r.next.world));
    r.how = r.ok ? "new_rejected_kept" : "new_rejected_stop";
    return r;
  };
  if (!cand || path_ahead(*cand, c.pose) < .40) {
    if (provider) { r.ok = provider->keep(c, plan, r.next); r.how = r.ok ? "keep" : "none"; }
    else { r.ok = plan.path == PathRequest::Parking || plan.path == PathRequest::None; r.how = "open_loop"; }   // 개루프 조향 / 정지
    return r;
  }
  const bool same = provider && cur.source == cand->source && !cur.arc && !cand->arc && cur.world.size() > 5 &&
                    c.t - cur.stamp >= 0 && c.t - cur.stamp <= cfg.equiv_age && std::abs(c.odo - cur.odo) <= cfg.equiv_m;
  if (!same) return approve_checked(*cand, "new");
  Polyline lo = to_local(c.pose, cur.world), ln = to_local(c.pose, cand->world);
  Overlap ov;
  if (!path_overlap(lo, ln, ov, 0., cfg.near_x) || ov.x.back() - ov.x.front() < cfg.overlap_min) return approve_checked(*cand, "new");
  double diff = 0; for (size_t i = 0; i < ov.x.size(); ++i) diff = std::max(diff, std::abs(ov.ya[i] - ov.yb[i]));
  // a) 동등 후보: 기존 경로가 새 후보만큼 앞을 덮고, 미션 검증을 통과하면 유지
  const double end_o = lo.empty() ? 0 : lo.back().x, end_n = ln.empty() ? 0 : ln.back().x;
  if (diff <= cfg.equiv_tol && end_o >= std::min(end_n, cfg.near_x) - .05 && path_ahead(cur, c.pose) >= .40 && provider->verify(c, plan, lo)) {
    r.ok = true; r.how = "equivalent_kept"; return r;
  }
  // b) 같은 통로 G2 연결
  if (diff > cfg.corridor_tol || diff < .025 || !provider->blend_ok(c, plan, cur)) return approve_checked(*cand, "new");
  const double k_cur = track_k(lo, v), k_new = track_k(ln, v);
  if (!std::isfinite(k_cur) || !std::isfinite(k_new) || std::abs(k_new - k_cur) < cfg.blend_dk) return approve_checked(*cand, "new");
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
  // G2 연결 실패: 같은 통로이고 기존 경로가 여전히 유효(미션 검증 + 전방 .40 m)하면 유지 (equiv_age/equiv_m 창 안에서만 -> 이후 신규 검토)
  if (path_ahead(cur, c.pose) >= .40 && provider->verify(c, plan, lo)) { r.ok = true; r.how = "g2_fail_kept"; return r; }
  return approve_checked(*cand, "new");
}
}  // namespace tt02
