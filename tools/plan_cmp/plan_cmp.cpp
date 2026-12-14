// 경로계획 후보 비교 시험 (R3.1h 설계 근거, 주행 코드와 분리된 도구). 동일 도로·장애물·차량모델·추종법칙·검증함수로 후보를 같은 조건에서 비교.
// 후보: SL0(목표 없는 LatticeSearch) / SLg(실제 주행 코드 LatticeSearch + RoadFrame.goal/goal_hard) / F5(Frenet 5차 샘플링) / CL(폐루프 rollout 샘플링)
// 합성 시뮬레이션 (실차·Jetson 시간 아님). 빌드·실행: tools/plan_cmp/run_plan_cmp.sh <tt02_core 빌드 디렉터리> [출력 디렉터리]
// 인자: plan_cmp keep|nokeep [시나리오 번호] [후보 이름]   출력: CSV (stdout)
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <functional>
#include "tt02_core/lattice.hpp"
#include "tt02_core/safety.hpp"
#include "tt02_core/tracking.hpp"
#include "tt02_core/vehicle.hpp"
using namespace tt02;

static Footprint FP; static SteerModel SM; static AvoidConfig AC;
static double ss(double u) { u = clip(u, 0., 1.); return u * u * (3 - 2 * u); }

struct Cum { Polyline c; std::vector<double> s; void build(const Polyline& p) { c = p; s.assign(p.size(), 0); for (size_t i = 1; i < p.size(); ++i) s[i] = s[i - 1] + norm(p[i] - p[i - 1]); } };
static Vec2 sdxy(const Cum& f, double s, double d) {
  size_t i = std::upper_bound(f.s.begin(), f.s.end(), s) - f.s.begin(); i = std::min(std::max<size_t>(i, 1), f.c.size() - 1);
  Vec2 a = f.c[i - 1], b = f.c[i]; double L = std::max(1e-9, f.s[i] - f.s[i - 1]), u = (s - f.s[i - 1]) / L; Vec2 t = (b - a) * (1 / L), p = a + (b - a) * u;
  return {p.x - t.y * d, p.y + t.x * d};
}
static double rect_dist(Vec2 q, const Pose2& p) {   // 점 - 차체 사각형 거리 (내부 0)
  double c = std::cos(p.yaw), s = std::sin(p.yaw), dx = q.x - p.x, dy = q.y - p.y, u = c * dx + s * dy, v = -s * dx + c * dy;
  double ex = std::max({0., -FP.rear - u, u - FP.front}), ey = std::max(0., std::abs(v) - FP.half); return std::hypot(ex, ey);
}

// ---------------- 시나리오 ----------------
struct Box { double s, d, ls, ld; };
struct Scn {
  const char* name; double kappa = 0; std::vector<Box> boxes; double goal = kNaN; double d0 = 0, h0 = 0, k0 = 0;
  double isl_s = -1; double s_end = 6.0; bool expect_ok = true;
};
struct World {
  Cum road; std::vector<double> lanes{.52, 0, -.52}; double dl = .78, dr = -.78;
  Polyline obs_w, isl_w; std::vector<std::pair<double, double>> isl_sd;
  double isl_s = -1;
  double isl_half(double s) const { if (isl_s < 0) return 0; double u = s - isl_s; if (u <= 0) return 0; if (u < .30) return .26 * ss(u / .30); return u < 2.3 ? .26 : (u < 2.6 ? .26 * (1 - ss((u - 2.3) / .3)) : 0); }
  void build(const Scn& c) {
    Polyline p; Pose2 q{-2, 0, 0};
    for (double s = 0; s <= 14; s += .025) { p.push_back({q.x, q.y}); kinematic_step(q, s < 2.3 ? 0. : c.kappa, 1., .025); }
    road.build(p); isl_s = c.isl_s < 0 ? -1 : c.isl_s + 2;
    for (auto& b : c.boxes) {   // 사각형 둘레 .02 m (LiDAR 가시면 단순화: 전체 둘레)
      double S = b.s + 2;
      for (double u = -b.ls / 2; u <= b.ls / 2 + 1e-9; u += .02) for (double v : {-b.ld / 2, b.ld / 2}) obs_w.push_back(sdxy(road, S + u, b.d + v));
      for (double v = -b.ld / 2; v <= b.ld / 2 + 1e-9; v += .02) for (double u : {-b.ls / 2, b.ls / 2}) obs_w.push_back(sdxy(road, S + u, b.d + v));
    }
    if (isl_s >= 0) for (double s = isl_s; s <= isl_s + 2.6; s += .05) { double h = isl_half(s); isl_sd.push_back({s, h}); isl_w.push_back(sdxy(road, s, h)); isl_sd.push_back({s, -h}); isl_w.push_back(sdxy(road, s, -h)); }
  }
};

// ---------------- 계획 입력 ----------------
struct In { RoadFrame rf; Polyline pts, obs, lines; double k0, v, goal; Polyline prev; };   // pts = 계획 제약(물체+섬), obs = 물체, lines = 섬 경계 기억
struct Out { bool ok = false; Polyline path; int tries = 0; std::string why; double speed=.30; bool lattice=false; };

// Production lattice with optional route goal.
static Out lattice_plan(const In& in, bool use_goal) {
  Out o; LatticeSearch P; P.cfg = AC; P.fp = FP;
  std::vector<Vec2> prev_sd;
  if (in.prev.size() > 3) { Projection pv = project(in.rf.center, {0, 0}); for (auto& q : in.prev) { Projection pr = project(in.rf.center, q); prev_sd.push_back({pr.station - pv.station, pr.lateral}); } }
  if (!use_goal || !std::isfinite(in.goal)) { AvoidPlan ap = P.plan(in.rf, in.obs, in.k0, in.v, prev_sd, .30, &in.lines); o.ok = ap.ok; o.path = ap.path; o.why = ap.reason; o.tries = ap.checked; o.speed=ap.speed; o.lattice=true; return o; }
  // 목표: 실제 주행 코드와 같은 RoadFrame.goal (섬 기억이 있으면 goal_hard = 목표 영역 밖 종단 금지, ObstacleMission::goal_road 와 같음)
  RoadFrame g = in.rf; g.goal = in.goal; g.goal_hard = !in.lines.empty();
  AvoidPlan ap = P.plan(g, in.obs, in.k0, in.v, prev_sd, .30, &in.lines); o.ok = ap.ok; o.path = ap.path; o.why = ap.reason; o.tries = ap.checked; o.speed=ap.speed; o.lattice=true; return o;
}

static bool corners_in(const RoadFrame& rf, const std::vector<Pose2>& poses) {
  for (auto& p : poses) for (double x : {-FP.rear, FP.front}) for (double y : {-FP.half, FP.half}) {
    double c = std::cos(p.yaw), s = std::sin(p.yaw); Projection pr = project(rf.center, {p.x + c * x - s * y, p.y + s * x + c * y});
    if (pr.lateral > rf.d_left + AC.edge_margin || pr.lateral < rf.d_right - AC.edge_margin) return false;
  }
  return true;
}
static double lane_terms(const In& in, double dT, double dcur) {
  if (std::isfinite(in.goal)) return 10 * (dT - in.goal) * (dT - in.goal);
  double b = kInf; for (double l : in.rf.lanes) b = std::min(b, std::abs(dT - l));
  return AC.w_end * b * b + AC.w_stay * (dT - dcur) * (dT - dcur);
}
static double prev_end_d(const In& in) { if (in.prev.size() < 2) return kNaN; return project(in.rf.center, in.prev.back()).lateral; }
static bool final_verify(const In& in, const Polyline& p) { double mc; std::string w; LatticeSearch P; P.cfg = AC; P.fp = FP; return P.verify(in.rf, p, in.obs, in.k0, in.v, length(p) - .2, &mc, &w, &in.lines); }

// F5: Frenet 5차 다항식 (Werling 2010 류, 시간 대신 s). 비용순 지연 충돌검사 -> 최종 rollout 검증 (실패 시 다음 후보, 최대 8)
static Out f5_plan(const In& in) {
  Out o; Cum f; f.build(in.rf.center); Projection pv = project(in.rf.center, {0, 0});
  const double s0 = pv.station, d0 = pv.lateral, dp0 = std::tan(clip(wrap(-pv.heading), -.6, .6));
  const double dpp0 = in.k0 * std::pow(1 + dp0 * dp0, 1.5);   // 직선 근사 (도로 곡률 무시: 곡선은 xy 곡률 검사로 거름)
  const double lo = in.rf.d_right + FP.half + AC.edge_margin, hi = in.rf.d_left - FP.half - AC.edge_margin;
  double dcur = 0, bd = kInf; for (double l : in.rf.lanes) if (std::abs(l - d0) < bd) { bd = std::abs(l - d0); dcur = l; }
  const double pe = prev_end_d(in);
  struct C { double cost, sT, dT; }; std::vector<C> cs;
  for (double sT = .6; sT <= 2.61; sT += .2) for (double dT = lo; dT <= hi + 1e-9; dT += .02) {
    // 5차 계수: d=a0..a5 s^5, 경계: (d0,dp0,dpp0) -> (dT,0,0)
    double T = sT, a0 = d0, a1 = dp0, a2 = dpp0 / 2, T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    double h = dT - a0 - a1 * T - a2 * T2, g = -a1 - 2 * a2 * T, k = -2 * a2;
    double a3 = (10 * h - 4 * g * T + k * T2 / 2) / T3, a4 = (-15 * h + 7 * g * T - k * T2) / T4, a5 = (6 * h - 3 * g * T + k * T2 / 2) / T5;
    double jerk = 0; for (double s = 0; s < T; s += .05) { double j = 6 * a3 + 24 * a4 * s + 60 * a5 * s * s; jerk += j * j * .05; }
    double c = lane_terms(in, dT, dcur) + .002 * jerk + .3 / T * (std::isfinite(in.goal) ? 1 : 0);
    if (std::isfinite(pe)) c += AC.w_prev * (dT - pe) * (dT - pe);
    cs.push_back({c, sT, dT});
  }
  std::sort(cs.begin(), cs.end(), [](const C& a, const C& b) { return a.cost < b.cost; });
  // 비용순 충돌검사 -> 충돌 없는 상위 12개에 여유(soft) 비용 추가 -> 최소부터 rollout 검증 (실패 시 다음, 최대 8)
  int coll_checked = 0; struct G { double cost; Polyline p; }; std::vector<G> good;
  for (auto& q : cs) {
    double T = q.sT, a0 = d0, a1 = dp0, a2 = dpp0 / 2, T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    double h = q.dT - a0 - a1 * T - a2 * T2, g = -a1 - 2 * a2 * T, k = -2 * a2;
    double a3 = (10 * h - 4 * g * T + k * T2 / 2) / T3, a4 = (-15 * h + 7 * g * T - k * T2) / T4, a5 = (6 * h - 3 * g * T + k * T2 / 2) / T5;
    Polyline p; std::vector<double> dd;
    for (double s = 0; s <= 3.0 + 1e-9; s += .025) { double d = s < T ? a0 + s * (a1 + s * (a2 + s * (a3 + s * (a4 + s * a5)))) : q.dT; dd.push_back(d); p.push_back(sdxy(f, s0 + s, d)); }
    p.front() = {0, 0};
    bool bad = false; for (double d : dd) if (d < lo - .005 || d > hi + .005) bad = true;
    std::vector<Pose2> poses; double kmax = 0;
    for (size_t i = 1; i + 1 < p.size(); ++i) {
      Vec2 a = p[i] - p[i - 1], b = p[i + 1] - p[i]; double kk = 2 * cross(a, b) / (norm(a) * norm(b) * norm(p[i + 1] - p[i - 1]) + 1e-12);
      if (i > 2) kmax = std::max(kmax, std::abs(kk)); poses.push_back({p[i].x, p[i].y, std::atan2(b.y + a.y, b.x + a.x)});
    }
    if (bad || kmax > .75) continue;
    if (++coll_checked > 400) break;
    double clear; if (SafetySupervisor::free_distance(poses, in.pts, FP, AC.margin, &clear) < length(p) - .1) continue;
    double c = q.cost; if (clear < AC.margin + AC.soft) c += AC.w_soft * (AC.margin + AC.soft - clear) * (AC.margin + AC.soft - clear);
    good.push_back({c, p}); if (good.size() >= 12) break;
  }
  std::sort(good.begin(), good.end(), [](const G& a, const G& b) { return a.cost < b.cost; });
  for (auto& g : good) { ++o.tries; if (final_verify(in, g.p)) { o.ok = true; o.path = g.p; o.why = "ok"; return o; } if (o.tries >= 8) break; }
  o.why = o.tries ? "verify_fail" : "no_candidate"; return o;
}

// CL: 폐루프 rollout 샘플링 (Kuwata 2009 CL-RRT 의 예측 방식): 기준선 = 도로 중심 + 횡이동 램프(smoothstep, 길이 L),
//   실제 추종법칙+조향응답 rollout 궤적으로 충돌·경계 판정 -> 실제 주행 궤적 = 검사 궤적. 게시 경로 = 기준선
static Out cl_plan(const In& in) {
  Out o; Cum f; f.build(in.rf.center); Projection pv = project(in.rf.center, {0, 0});
  const double s0 = pv.station, d0 = pv.lateral;
  const double lo = in.rf.d_right + FP.half + AC.edge_margin, hi = in.rf.d_left - FP.half - AC.edge_margin;
  double dcur = 0, bd = kInf; for (double l : in.rf.lanes) if (std::abs(l - d0) < bd) { bd = std::abs(l - d0); dcur = l; }
  const double pe = prev_end_d(in);
  double best = kInf; Polyline bp;
  for (double dT = lo; dT <= hi + 1e-9; dT += .04) for (double L : {.5, .9, 1.3, 1.7}) {
    Polyline p; for (double s = 0; s <= 3.0 + 1e-9; s += .025) p.push_back(sdxy(f, s0 + s, d0 + (dT - d0) * ss(s / L)));
    p.front() = {0, 0};
    Reference r; std::vector<Pose2> poses; if (!r.build(p) || !rollout(r, nullptr, Pose2{}, in.k0, in.v, 2.5, SM, poses)) continue;
    double clear; if (SafetySupervisor::free_distance(poses, in.pts, FP, AC.margin, &clear) < 2.5 - .05) continue;
    if (!corners_in(in.rf, poses)) continue;
    double c = lane_terms(in, dT, dcur) + (std::isfinite(in.goal) ? .3 * L : .05 / L);
    if (clear < AC.margin + AC.soft) c += AC.w_soft * (AC.margin + AC.soft - clear) * (AC.margin + AC.soft - clear);
    if (std::isfinite(pe)) c += AC.w_prev * (dT - pe) * (dT - pe);
    if (c < best) { best = c; bp = p; }
    ++o.tries;
  }
  if (bp.empty()) { o.why = "no_candidate"; return o; }
  o.ok = final_verify(in, bp); o.path = bp; o.why = o.ok ? "ok" : "verify_fail"; return o;
}

// ---------------- 폐루프 시험 (10 Hz 계획, 30 Hz 추종) ----------------
struct Res { bool pass = false; int plans = 0, fails = 0, stall = 0; double minclr = kInf, isl_in = 0, edge_out = 0, reach = kNaN, kmax = 0, krate = 0, ms = 0, msmax = 0; double vt = 0; std::string end; };
using Planner = std::function<Out(const In&)>;
static Res run(const Scn& sc, Planner pl, bool keep) {
  World w; w.build(sc); Res r; bool lattice=false; double target=.30;
  Pose2 P = {0, 0, 0}; { Vec2 q = sdxy(w.road, 2 + 0, sc.d0); P = {q.x, q.y, sc.h0}; }
  double k = sc.k0, v = .30, t = 0; Polyline path_w; Polyline isl_mem; int stall = 0;
  const double end_s = 2 + sc.s_end;
  for (int it = 0; it < 600; ++it) {
    // 입력: 도로(차량 근처 -0.6~4.0 m), LiDAR(3 m 이내 장애물 점), 섬 경계(관측 2.4 m 이내 -> 기억)
    Projection pv = project(w.road.c, {P.x, P.y});
    if (pv.station >= end_s) { r.pass = true; r.end = "end"; break; }
    In in; in.k0 = k; in.v = v; in.goal = sc.goal;
    for (size_t i = 0; i < w.road.c.size(); ++i) if (w.road.s[i] > pv.station - .6 && w.road.s[i] < pv.station + 4.0) in.rf.center.push_back(P.to_local(w.road.c[i]));
    in.rf.lanes = w.lanes; in.rf.d_left = w.dl; in.rf.d_right = w.dr;
    for (auto& q : w.obs_w) { Vec2 l = P.to_local(q); if (norm(l) < 3.0) { in.pts.push_back(l); in.obs.push_back(l); } }
    for (auto& q : w.isl_w) { Vec2 l = P.to_local(q); if (l.x > .3 && l.x < 2.4) { bool dup = false; for (auto& m : isl_mem) if (norm(m - q) < 1e-6) dup = true; if (!dup) isl_mem.push_back(q); } }
    for (auto& m : isl_mem) { in.pts.push_back(P.to_local(m)); in.lines.push_back(P.to_local(m)); }
    if (path_w.size() > 1) in.prev = to_local(P, path_w);
    // 유지 정책 (모든 후보 공통): 기존 경로 검증 통과 + 잔여 >= 1.4 m + (목표 있으면 끝이 목표 ±.10) 이면 유지
    bool kept = false;
    if (keep && in.prev.size() > 5) {
      Projection pe = project(in.rf.center, in.prev.back()); Projection p0 = project(in.prev, {0, 0});
      double ahead = length(in.prev) - p0.station;
      bool fit = !std::isfinite(sc.goal) || std::abs(pe.lateral - sc.goal) <= .10;
      double mc; std::string why; LatticeSearch V; V.cfg = AC; V.fp = FP;
      if (ahead >= 1.4 && fit && V.verify(in.rf, in.prev, in.obs, k, v, std::max(.5, ahead - .45), &mc, &why, &in.lines, lattice, target) && mc >= AC.keep_clear) kept = true;
    }
    if (!kept) {
      auto t0 = std::chrono::steady_clock::now(); Out o = pl(in);
      double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); r.ms += ms; r.msmax = std::max(r.msmax, ms); ++r.plans;
      if (o.ok) { path_w = to_world(P, o.path); target=o.speed; lattice=o.lattice; }
      else {   // 실패: 기존 경로 재검증되면 유지, 아니면 정지
        ++r.fails; double mc; std::string why; LatticeSearch V; V.cfg = AC; V.fp = FP;
        if (!(in.prev.size() > 5 && V.verify(in.rf, in.prev, in.obs, k, v, 1.0, &mc, &why, &in.lines, lattice, target))) path_w.clear();
      }
    }
    // 추종 0.1 s (경로 없으면 정지)
    if (path_w.size() < 2) { v = 0; if (++stall > 30) { r.end = "stall"; break; } ++r.stall; } else { stall = 0; v = target; }
    for (int j = 0; j < 3; ++j) {
      double kc = k;
      if (v > 0) { Reference ref; ref.lattice=lattice; TrackCmd tc; Polyline l = to_local(P, path_w); if (ref.build(l) && geometric_track(ref, v, Pose2{}, nullptr, tc)) kc = tc.k; }
      double k1 = SM.response(k, kc, 1. / 30); r.krate = std::max(r.krate, std::abs(k1 - k) * 30); k = k1; r.kmax = std::max(r.kmax, std::abs(k));
      kinematic_step(P, k, v, 1. / 30); t += 1. / 30;
    }
    // 평가: 실제 장애물 이격, 섬 침범량, 도로 경계 이탈, 목표 도달
    for (auto& q : w.obs_w) r.minclr = std::min(r.minclr, rect_dist(q, P));
    double c = std::cos(P.yaw), s = std::sin(P.yaw);
    for (double x : {-FP.rear, 0., FP.front}) for (double y : {-FP.half, 0., FP.half}) {
      Projection q = project(w.road.c, {P.x + c * x - s * y, P.y + s * x + c * y}); double hw = w.isl_half(q.station);
      if (hw > 0) r.isl_in = std::max(r.isl_in, hw - std::abs(q.lateral));
      r.edge_out = std::max(r.edge_out, std::abs(q.lateral) - .78);
    }
    Projection pn = project(w.road.c, {P.x, P.y});
    if (std::isfinite(sc.goal) && !std::isfinite(r.reach) && std::abs(pn.lateral - sc.goal) < .05) r.reach = pn.station - 2;
  }
  if (r.end.empty()) r.end = "timeout";
  if (r.minclr <= 1e-6 || r.isl_in > 1e-3) r.pass = false;
  r.vt = t; return r;
}

int main(int argc, char** argv) {
  bool keep = argc > 1 && !std::strcmp(argv[1], "keep"); int only = argc > 2 ? std::atoi(argv[2]) : -1; const char* onlyp = argc > 3 ? argv[3] : nullptr;
  std::vector<Scn> S = {
    {"S1_box_center", 0, {{1.4, 0, .15, .20}}},
    {"S2_consecutive", 0, {{1.2, 0, .15, .20}, {2.4, -.52, .15, .20}, {3.6, .52, .15, .20}}},
    {"S3_goal_1lane", 0, {}, .52},
    {"S4_goal_2lane", 0, {}, .52, -.52},
    {"S5_goal_blocked_then_free", 0, {{1.0, .52, .15, .20}}, .52},
    {"S6_box_and_goal", 0, {{1.3, 0, .15, .20}}, -.52},
    {"S7_island_goalA_apex2.2", 0, {}, .52, 0, 0, 0, 2.2},
    {"S8_island_goalA_apex1.0", 0, {}, .52, 0, 0, 0, 1.0, 6.0, false},
    {"S9_island_noGoal_apex2.0", 0, {}, kNaN, 0, 0, 0, 2.0, 6.0, false},
    {"S10_state_err_box", 0, {{1.3, 0, .15, .20}}, kNaN, .08, .14, -.5},
    {"S11_curve_R2_box", .5, {{2.0 + .3, 0, .15, .20}}},
    {"S12_curve_R2_goal_out", .5, {}, -.52},
  };
  std::vector<std::pair<const char*, Planner>> PL = {
    {"SL0", [](const In& i) { return lattice_plan(i, false); }}, {"SLg", [](const In& i) { return lattice_plan(i, true); }},
    {"F5", f5_plan}, {"CL", cl_plan}};
  std::printf("keep=%d\nscenario,planner,pass,end,plans,fails,stall_ticks,min_clear,island_in,edge_out,reach_s,kmax,krate,ms_avg,ms_max\n", keep);
  for (size_t si = 0; si < S.size(); ++si) for (auto& [n, p] : PL) { auto& sc = S[si];
    if (only >= 0 && int(si) != only) continue; if (onlyp && std::strcmp(onlyp, n)) continue;
    if (!std::strcmp(n, "SLg") && !std::isfinite(sc.goal)) continue;
    Res r = run(sc, p, keep);
    std::printf("%s,%s,%d,%s,%d,%d,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f\n", sc.name, n, r.pass, r.end.c_str(), r.plans, r.fails, r.stall, r.minclr, r.isl_in, r.edge_out, r.reach, r.kmax, r.krate, r.plans ? r.ms / r.plans : 0, r.msmax); std::fflush(stdout);
  }
}
