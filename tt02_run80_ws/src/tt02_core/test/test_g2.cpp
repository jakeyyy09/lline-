// R2-C 경로 전환 회귀 시험: TrajectoryPlanner 의 G2 연결(Run76 5차 Hermite) + 동등 후보 재계획 억제 + 보간 금지 조건.
// 합성 입력(world = 현재 차량좌표, 자세 원점). 모터·ROS 미사용.
#include <cstdio>
#include <cstring>
#include "tt02_core/trajectory_planner.hpp"
#include "tt02_core/tracking.hpp"
#if __has_include("tt02_core/g2_join.hpp")
#include "tt02_core/g2_join.hpp"
#define HAVE_G2 1
#endif
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const char* detail = "") { std::printf("%-46s %s %s\n", name, ok ? "PASS" : "FAIL", detail); fails += !ok; }

static Polyline line_y(double y, double x0 = -.3, double x1 = 2.0, double dx = .025) { Polyline p; for (double x = x0; x <= x1 + 1e-9; x += dx) p.push_back({x, y}); return p; }

// 시험용 경로 제공 미션 (R2-C 인터페이스 blend_ok/verify 는 수정 전에는 존재하지 않아 호출되지 않음)
struct FakeProvider : PathMission {
  bool blend = true, accept = true, veto_curved = false; double veto_y = kNaN; mutable int verify_calls = 0;
  const char* name() const override { return "FAKE"; }
  void reset() override {}
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override { return {}; }
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override { return cur.world.size() > 1; }
  bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath&) const { return blend; }
  bool verify(const PlanContext&, const MissionPlan&, const Polyline& local) const {
    ++verify_calls; if (!accept || !usable_path(local, .5, 6)) return false;
    double lo = 1e9, hi = -1e9; for (const auto& q : local) { lo = std::min(lo, q.y); hi = std::max(hi, q.y); }
    if (veto_curved && hi - lo > 1e-6) return false;                       // 연결(곡선) 경로만 거부
    if (std::isfinite(veto_y) && std::abs(lo - veto_y) < 1e-6 && std::abs(hi - veto_y) < 1e-6) return false;  // 특정 직선만 거부
    return true;
  }
};

static double k_of(const Polyline& world, double speed) {
  Reference r; TrackCmd tc; if (!r.build(world) || !geometric_track(r, speed, Pose2{}, nullptr, tc)) return kNaN; return tc.k;
}
static ActivePath path(Polyline w, PathSource s, double stamp, uint32_t seq) { ActivePath a; a.world = std::move(w); a.source = s; a.stamp = stamp; a.odo = 5 - (10 - stamp) * .4; a.seq = seq; return a; }
static double y_at(const Polyline& p, double x) {
  for (size_t i = 1; i < p.size(); ++i) if ((p[i - 1].x - x) * (p[i].x - x) <= 0 && p[i].x != p[i - 1].x) {
    double u = (x - p[i - 1].x) / (p[i].x - p[i - 1].x); return p[i - 1].y + u * (p[i].y - p[i - 1].y); }
  return kNaN;
}
static bool same(const Polyline& a, const Polyline& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) if (norm(a[i] - b[i]) > 1e-9) return false;
  return true;
}

int main() {
  PlanContext c; c.t = 10; c.odo = 5; c.speed = .40; c.k = 0; c.pose = {0, 0, 0};
  MissionPlan plan; plan.path = PathRequest::Lane; plan.v_cap = .40;
  char buf[200];
  // ---------- 1. 같은 미션 재계획 경로가 차량 위치에서 방향이 4.6° 꺾임: 직접 전환 시 조향 점프 -> G2 연결 경로 ----------
  {
    TrajectoryPlanner arb; FakeProvider fp;
    ActivePath cur = path(line_y(0), PathSource::Lane, c.t - .10, 7);
    Polyline kink; for (double x = -.3; x <= 2.0 + 1e-9; x += .025) kink.push_back({x, .08 * std::max(x + .10, 0.)});
    std::optional<ActivePath> cand = path(kink, PathSource::Lane, c.t, 0);
    double k_new = k_of(cand->world, c.speed);
    TrajectoryResult r = arb.decide(c, plan, cur, cand, &fp);
    double k_next = k_of(r.next.world, c.speed);
    std::snprintf(buf, sizeof buf, "|k_new|=%.2f |k_next|=%.2f n=%zu", std::abs(k_new), std::abs(k_next), r.next.world.size());
    check("bridge: direct switch jump >= .10 (precondition)", std::abs(k_new) >= .10, buf);
    check("bridge: steer jump reduced by > .05", r.ok && std::abs(k_next) + .05 < std::abs(k_new), buf);
    check("bridge: keeps current path near vehicle", std::abs(y_at(r.next.world, .03)) < .005);
    check("bridge: rejoins new observation ahead", std::abs(y_at(r.next.world, 1.40) - y_at(kink, 1.40)) < .005);
    std::vector<double> ks = path_curvatures(r.next.world); double kmax = 0, dk = 0;
    for (size_t i = 0; i < ks.size(); ++i) { kmax = std::max(kmax, std::abs(ks[i])); if (i) dk = std::max(dk, std::abs(ks[i] - ks[i - 1])); }
    std::snprintf(buf, sizeof buf, "max|k|=%.3f max|dk|/sample=%.3f", kmax, dk);
    check("bridge: curvature bounded and continuous", kmax <= 1.01 && dk < .25, buf);
    check("bridge: final path verified by mission", fp.verify_calls > 0);
    check("bridge: approved as new path (seq advanced)", r.approved && r.next.seq != cur.seq);
  }
  // ---------- 2. 동등 후보(1 cm 이내)는 재승인하지 않음 (재계획 억제) ----------
  {
    TrajectoryPlanner arb; FakeProvider fp;
    ActivePath cur = path(line_y(0), PathSource::Avoid, c.t - .10, 7);
    std::optional<ActivePath> cand = path(line_y(.008), PathSource::Avoid, c.t, 0);
    TrajectoryResult r = arb.decide(c, plan, cur, cand, &fp);
    check("equivalent: current path retained", r.ok && !r.approved && r.next.seq == 7 && same(r.next.world, cur.world));
    check("equivalent: retained path re-verified", fp.verify_calls > 0);
    // R3: 기존 경로만 재검증 실패 -> 검증된 신규 경로 승인 (원 시험 의도 유지)
    fp.veto_y = 0; fp.verify_calls = 0;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("equivalent: re-verify fails -> new path approved", r.ok && r.approved && same(r.next.world, cand->world));
    // R3: 신규 후보까지 검증 실패 -> 승인 금지, 유효 경로 없음 -> 정지 (구 시험은 이 경우에도 신규 승인을 기대했음)
    fp.veto_y = kNaN; fp.accept = false;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("equivalent: all fail verify -> stop (no approval)", !r.ok && !r.approved, r.how);
  }
  // ---------- 3. 오래된 확정 경로는 동등해도 교체 ----------
  {
    TrajectoryPlanner arb; FakeProvider fp;
    ActivePath cur = path(line_y(0), PathSource::Avoid, c.t - .80, 7);
    std::optional<ActivePath> cand = path(line_y(.008), PathSource::Avoid, c.t, 0);
    TrajectoryResult r = arb.decide(c, plan, cur, cand, &fp);
    check("stale current (0.8 s): new path approved", r.approved && same(r.next.world, cand->world));
  }
  // ---------- 4. 보간 금지: 원호 / 미션 전환 / 연결 불허 미션 / 검증 실패 / 다른 통로 ----------
  {
    TrajectoryPlanner arb; FakeProvider fp;
    ActivePath cur = path(line_y(0), PathSource::Arc, c.t - .10, 7); cur.arc = ArcModel{0, .5, 0, .5, 1, kPi / 2};
    std::optional<ActivePath> cand = path(line_y(.06), PathSource::Arc, c.t, 0); cand->arc = ArcModel{0, .56, 0, .5, 1, kPi / 2};
    TrajectoryResult r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: arc tracking", r.approved && same(r.next.world, cand->world) && r.next.arc.has_value());
    cur = path(line_y(0), PathSource::Lane, c.t - .10, 7); cand = path(line_y(.06), PathSource::Avoid, c.t, 0);
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: mission change (Lane->Avoid)", r.approved && same(r.next.world, cand->world));
    cand = path(line_y(.06), PathSource::Lane, c.t, 0); fp.blend = false;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: mission disallows (corner inner line)", r.approved && same(r.next.world, cand->world));
    // R3: 연결 경로 검증 실패 + 기존 경로 유효 -> 기존 경로 유지 (구 시험은 신규 직접 승인을 기대했음)
    fp.blend = true; fp.veto_curved = true;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: bridge fails verify, current valid -> kept", r.ok && !r.approved && r.next.seq == 7, r.how);
    // R3: 연결 실패 + 기존 경로 무효 -> 검증된 신규 경로 직접 승인 (원 시험 의도)
    fp.veto_y = 0;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: bridge fails, current invalid -> new", r.ok && r.approved && same(r.next.world, cand->world), r.how);
    fp.veto_curved = false; fp.veto_y = kNaN;
    // R3: 전부 실패 -> 정지
    fp.veto_y = kNaN; fp.accept = false;
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: all fail -> stop", !r.ok && !r.approved, r.how);
    fp.accept = true; cand = path(line_y(.30), PathSource::Lane, c.t, 0);
    r = arb.decide(c, plan, cur, cand, &fp);
    check("no blend: other corridor (30 cm)", r.approved && same(r.next.world, cand->world));
    cand = path(line_y(.06, -.3, .35), PathSource::Lane, c.t, 0);
    r = arb.decide(c, plan, cur, cand, &fp);
    check("short candidate (<.40 m ahead): keep current", r.ok && !r.approved && r.next.seq == 7);
  }
#ifdef HAVE_G2
  // ---------- 5. 5차 Hermite 연결기 단위 시험 ----------
  {
    Polyline a = line_y(0), b; for (double x = -.3; x <= 2.0; x += .025) b.push_back({x, .02 + .05 * x * x});   // 곡률 있는 새 경로
    int i = 0, j = 0; for (int q = 0; q < int(a.size()); ++q) if (a[q].x <= .10) i = q;
    for (int q = 0; q < int(b.size()); ++q) if (b[q].x <= 1.0) j = q;
    Polyline mid; bool ok = hermite_bridge(a, i, b, j, .30, 2.5, 1., mid);
    check("hermite: connection generated", ok && mid.size() >= 8);
    if (ok) {
      std::snprintf(buf, sizeof buf, "p0=%.1e p1=%.1e", norm(mid[0] - a[i]), norm(mid.back() - b[j]));
      check("hermite: G0 endpoints", norm(mid[0] - a[i]) < 1e-9 && norm(mid.back() - b[j]) < 1e-9, buf);
      // 결합 경로 a[:i]+mid+b[j+1:] 전체의 이산 방향·곡률 연속: 연결점 전후 방향 꺾임, 곡률 변화율(|dk/ds|*v) <= 2.5 + .25
      Polyline p(a.begin(), a.begin() + i); p.insert(p.end(), mid.begin(), mid.end()); p.insert(p.end(), b.begin() + j + 1, b.end());
      Reference g; g.build(p); double rr = 0, hk = 0;
      for (size_t q = 1; q < g.k.size(); ++q) rr = std::max(rr, std::abs(g.k[q] - g.k[q - 1]) / (g.mid[q] - g.mid[q - 1]));
      for (size_t q = 1; q < g.h.size(); ++q) hk = std::max(hk, std::abs(g.h[q] - g.h[q - 1]));
      std::snprintf(buf, sizeof buf, "max|dk/ds|*v=%.2f max seg turn=%.2fdeg", rr * .30, hk * 180 / kPi);
      check("hermite: G1/G2 continuity of joined path", rr * .30 <= 2.75 && hk * 180 / kPi < 2.0, buf);
      Polyline naive(a.begin(), a.begin() + i + 1);   // 대조: 직선(G0)으로만 이어 붙임
      for (int q = 1; q < 36; ++q) naive.push_back(a[i] + (b[j] - a[i]) * (q / 36.));
      naive.insert(naive.end(), b.begin() + j, b.end());
      Reference gn; gn.build(naive); double hn = 0;
      for (size_t q = 1; q < gn.h.size(); ++q) hn = std::max(hn, std::abs(gn.h[q] - gn.h[q - 1]));
      double rn = hn * 180 / kPi;
      std::snprintf(buf, sizeof buf, "naive max seg turn=%.2fdeg", rn);
      check("hermite: naive G0 splice has heading kink (control)", rn > 2.0, buf);
    }
    Polyline far = line_y(.50); for (int q = 0; q < int(far.size()); ++q) if (far[q].x <= .95) j = q;
    check("hermite: rejects lateral jump beyond bounds", !hermite_bridge(a, i, far, j, .40, 2.5, 1., mid) || !g2_candidates(a, far, .40, 2.5, nullptr, nullptr, 1).size());
  }
#endif
  std::printf("TOTAL FAIL = %d\n", fails);
  return fails ? 1 : 0;
}
