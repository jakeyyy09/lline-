// 합성 90° 코너 시퀀스: 안쪽선 추종 -> 원호 고정 -> 안쪽선 가림(blind) 유지 -> 출구 정렬 해제.
// 합성 시뮬레이션 검증이며 실제 카메라/주행 검증이 아님.
#include <cstdio>
#include <cstdlib>
#include "tt02_core/corner.hpp"
using namespace tt02;

struct Road {  // 직선(-3..0) + 반경 rc 90° 선회 + 직선 3 m, dir=+1 좌회전
  double rc; int dir;
  Pose2 at(double s) const {
    double L = rc * kPi / 2;
    if (s < 0) return {s, 0, 0};
    if (s <= L) { double a = s / rc; return {rc * std::sin(a), dir * rc * (1 - std::cos(a)), dir * a}; }
    Pose2 e{rc, dir * rc, dir * kPi / 2}; double u = s - L; return {e.x + u * std::cos(e.yaw), e.y + u * std::sin(e.yaw), e.yaw};
  }
  Vec2 edge(double s, double off) const { Pose2 p = at(s); return {p.x - std::sin(p.yaw) * off, p.y + std::cos(p.yaw) * off}; }
};
static Polyline visible(const Road& r, double off, const Pose2& v) {
  Polyline out;
  for (double s = -3; s < 3.0 + r.rc * 2; s += .01) {
    Vec2 q = v.to_local(r.edge(s, off));
    if (q.x >= .45 && q.x <= 1.80 && std::abs(q.y) <= 1.03) out.push_back(q);
  }
  return out;
}
static int run(double rc, int dir, bool occlude, int& fails) {
  Road road{rc, dir}; CornerTracker ct; double L = rc * kPi / 2;
  bool locked = false, wrong = false, blind_ok = true, exited = false; int blind_frames = 0; double lock_s = 1e9, exit_s = 1e9, rad_err = 0;
  for (int i = 0; i < 1000; ++i) {
    double s = -1.6 + .02 * i, t = .05 * i; if (s > L + 2.2) break;
    Pose2 v = road.at(s);
    Polyline left = visible(road, .26, v), right = visible(road, -.26, v);
    bool hide = occlude && s > .25 * L && s < .55 * L;
    Polyline& inner = dir > 0 ? left : right;
    if (hide) inner.clear();
    const Polyline* lp = left.size() >= 8 ? &left : nullptr; const Polyline* rp = right.size() >= 8 ? &right : nullptr;
    Polyline center = (lp && rp) ? pair_center(left, right) : Polyline{};
    auto o = ct.update(lp, rp, center, v, s + 1.6, t);
    if (o.direction == -dir) wrong = true;
    if (o.use_arc && !locked) { locked = true; lock_s = s; rad_err = std::abs(ct.inner()->radius - (rc - .26)); }
    if (hide && locked) { ++blind_frames; if (!o.use_arc || !ct.arc_allowed(v, s + 1.6, t)) blind_ok = false; }
    if (locked && o.direction == 0 && !exited && s > L * .5) { exited = true; exit_s = s - L; }
  }
  bool ok = locked && !wrong && exited && (!occlude || (blind_frames > 0 && blind_ok));
  std::printf("rc=%.2f dir=%+d occlude=%d lock_s=%.3f(arcL %.3f) inner_radius_err=%.3f blind_frames=%d blind_ok=%d exit_after=%.3f wrong=%d -> %s\n",
              rc, dir, occlude, lock_s, L, rad_err, blind_frames, blind_ok, exit_s, wrong, ok ? "PASS" : "FAIL");
  if (!ok) ++fails;
  return ok;
}
int main() {
  int fails = 0;
  for (double rc : {.60, .90, 1.20, 1.50}) for (int d : {1, -1}) for (bool oc : {false, true}) run(rc, d, oc, fails);
  // 직선 도로: 코너 방향이 생기면 안 됨
  { CornerTracker ct; bool bad = false; Road road{1e3, 1};
    for (int i = 0; i < 200; ++i) { Pose2 v{.02 * i - 3, 0, 0}; Polyline l = visible(road, .26, v), r = visible(road, -.26, v);
      auto o = ct.update(&l, &r, pair_center(l, r), v, .02 * i, .05 * i); if (o.direction || !o.reference_valid) bad = true; }
    std::printf("straight: %s\n", bad ? "FAIL" : "PASS"); if (bad) ++fails; }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
