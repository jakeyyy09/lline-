// 장애물 회피 폐루프 (합성 시뮬레이션, 실차 아님)
// 직선 3차로(폭 0.52 m, 경계 ±0.78 m) + 사각 장애물. LiDAR 10 Hz 광선추적(1°), 카메라 obstacle 검출 10 Hz.
// 계획 20 Hz(미션 + CorridorPlanner), 조향 30 Hz(geometric_track + SteerModel), 안전/속도 50 Hz(SafetySupervisor + SpeedPlanner + SpeedPI + LongPlant).
#include <cstdio>
#include <cstring>
#include "tt02_core/avoid.hpp"
#include "tt02_core/mission.hpp"
#include "tt02_core/safety.hpp"
#include "tt02_core/sim_plant.hpp"
#include "tt02_core/speed_control.hpp"
#include "tt02_core/speed_planner.hpp"
using namespace tt02;

struct Box { double cx, cy, lx, ly; };
struct Scenario { const char* name; std::vector<Box> boxes; bool expect_pass; double x_end; double y0 = 0; };
static const double LANES[3] = {.52, 0., -.52}, EDGE = .78;

static bool ray_box(Vec2 o, Vec2 d, const Box& b, double& t) {
  double tx0 = (b.cx - b.lx / 2 - o.x) / d.x, tx1 = (b.cx + b.lx / 2 - o.x) / d.x, ty0 = (b.cy - b.ly / 2 - o.y) / d.y, ty1 = (b.cy + b.ly / 2 - o.y) / d.y;
  double tmin = std::max(std::min(tx0, tx1), std::min(ty0, ty1)), tmax = std::min(std::max(tx0, tx1), std::max(ty0, ty1));
  if (tmax < 0 || tmin > tmax) return false; t = tmin > 0 ? tmin : tmax; return true;
}
static double body_clear(const Pose2& p, const Box& b) {   // 차체 사각형 vs 장애물 사각형 최소거리 (근사: 모서리 샘플)
  double best = kInf; Footprint f;
  for (double x = -f.rear; x <= f.front + 1e-9; x += .03) for (double y = -f.half; y <= f.half + 1e-9; y += .03) {
    double c = std::cos(p.yaw), s = std::sin(p.yaw); Vec2 q{p.x + c * x - s * y, p.y + s * x + c * y};
    double dx = std::max(0., std::abs(q.x - b.cx) - b.lx / 2), dy = std::max(0., std::abs(q.y - b.cy) - b.ly / 2);
    best = std::min(best, std::hypot(dx, dy));
  }
  return best;
}
static RoadFrame road_at(const Pose2& p) {   // 인식 결과 모사: 자차가 있는 차로의 중심선 (차량좌표)
  double lane = LANES[0], bd = kInf; for (double l : LANES) if (std::abs(p.y - l) < bd) { bd = std::abs(p.y - l); lane = l; }
  RoadFrame r; Polyline w; for (double x = p.x - .4; x <= p.x + 3.2; x += .05) w.push_back({x, lane});
  r.center = to_local(p, w); for (double l : LANES) r.lanes.push_back(l - lane);
  r.d_left = EDGE - lane; r.d_right = -EDGE - lane; return r;
}

#include <chrono>
struct Result { std::vector<double> dev, plan_ms; bool collided = false, passed = false, aligned = false, stopped_safe = false; double min_clear = kInf, t = 0, x = 0, y = 0, yaw = 0; int replans = 0, brakes = 0, no_path_ticks = 0; double max_k = 0; };

static Result run(const Scenario& sc, bool verbose) {
  MissionConfig mc; mc.start_state = "LANE"; mc.v_cruise = .5;
  MissionSequencer ms(mc); SpeedPlanner spd; spd.decel = mc.stop_profile_decel; SpeedPI pi; LongPlant car;
  SafetySupervisor sup; CorridorPlanner cp; SteerModel sm; LidarConfig lc; Footprint fp;
  Pose2 pose{0, sc.y0, 0}; double k = 0, kcmd = 0; car.v = 0;
  ScanFrame scan; bool have_scan = false; Polyline path_w; double plan_stamp = -1; MissionPlan plan; bool avoid_path_ok = true, avoid_done = false;
  Result R; bool prev_brake = false; double next_scan = 0, next_plan = 0, next_steer = 0;
  std::vector<Vec2> prev_sd; Polyline avoid_w; bool start_sent = false;
  for (int it = 0; it < 50 * 60; ++it) {
    double t = it * .02;
    if (t >= next_scan) {   // LiDAR
      next_scan += .1; scan.stamp = t; scan.pose = pose; scan.pose_ok = true; scan.pts.clear();
      Vec2 o{pose.x + lc.lx * std::cos(pose.yaw), pose.y + lc.lx * std::sin(pose.yaw)};
      for (int a = 0; a < 360; ++a) {
        double ang = a * kPi / 180; Vec2 d{std::cos(ang), std::sin(ang)}; double best = lc.rmax, tt;
        for (auto& b : sc.boxes) if (ray_box(o, d, b, tt) && tt < best) best = tt;
        if (best >= lc.rmax) continue;
        Vec2 q = pose.to_local({o.x + d.x * best, o.y + d.y * best});
        if (q.x < lc.roi_x0 || q.x > lc.roi_x1 || q.y < lc.roi_y0 || q.y > lc.roi_y1 || in_self(lc, fp, q)) continue;
        scan.pts.push_back(q);
      }
      have_scan = true;
    }
    Polyline pts_now; if (have_scan) pts_now = to_local(pose, to_world(scan.pose, scan.pts));
    if (t >= next_plan) {   // 계획 20 Hz
      next_plan += .05;
      RoadFrame road = road_at(pose);
      MissionInput in; in.t = t; in.odo = car.odo; in.speed = car.v; in.new_det_frame = true;
      for (auto& b : sc.boxes) { Vec2 q = pose.to_local({b.cx - b.lx / 2, b.cy}); if (q.x > .45 && q.x < 1.8 && std::abs(q.y) < .9) in.dets.push_back({"obstacle", .8, q.x, q.y, t}); }
      Projection pv = project(road.center, {0, 0});
      double lane_d = 0, bd = kInf; for (double l : road.lanes) if (std::abs(l - pv.lateral) < bd) { bd = std::abs(l - pv.lateral); lane_d = l; }
      in.lane_blocked = CorridorPlanner::lane_blocked(road, pts_now, lane_d, 1.6, .20);
      in.avoid_path_ok = avoid_path_ok; in.avoid_done = avoid_done;
      if (!start_sent) { ms.start(); start_sent = true; }
      plan = ms.update(in); avoid_done = false;
      if (plan.path == PathRequest::Avoid) {
        // 이전 계획 -> 현재 도로좌표
        prev_sd.clear();
        if (avoid_w.size() > 3) { Polyline loc = to_local(pose, avoid_w); for (auto& q : loc) { Projection pr = project(road.center, q); prev_sd.push_back({pr.station - pv.station, pr.lateral}); } }
        auto c0 = std::chrono::steady_clock::now();
        AvoidPlan ap = cp.plan(road, pts_now, k, std::max(car.v, .2), prev_sd);
        R.plan_ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - c0).count());
        if (ap.ok && prev_sd.size() > 5) {   // 연속 계획 간 횡위치 변화 (s 0.3~2.0 m)
          double mx = 0;
          for (size_t q = 0; q < ap.s.size(); ++q) { double s1 = ap.s[q]; if (s1 < .3 || s1 > 2.0) continue;
            for (size_t r = 1; r < prev_sd.size(); ++r) if (prev_sd[r - 1].x <= s1 && prev_sd[r].x >= s1) { double f = (s1 - prev_sd[r - 1].x) / std::max(1e-9, prev_sd[r].x - prev_sd[r - 1].x); mx = std::max(mx, std::abs(ap.d[q] - (prev_sd[r - 1].y + f * (prev_sd[r].y - prev_sd[r - 1].y)))); break; } }
          R.dev.push_back(mx);
        }
        if (ap.ok) { avoid_w = to_world(pose, ap.path); path_w = avoid_w; ++R.replans; avoid_path_ok = true; }
        else {
          std::string why; double mc2;
          bool keep = avoid_w.size() > 5 && cp.verify(road, to_local(pose, avoid_w), pts_now, k, std::max(car.v, .2), 1.0, &mc2, &why);
          avoid_path_ok = keep; if (!keep) ++R.no_path_ticks;
          if (verbose) std::printf("  t=%.2f plan fail %s keep=%d\n", t, ap.reason.c_str(), keep);
        }
        // 회피 종료: 자차 차로 전방 1.4 m 비어 있음 + 차로 중심 ±0.05 + 평행 ±3°
        double hrel = wrap(0. - pv.heading);
        bool lane_free = !CorridorPlanner::lane_blocked(road, pts_now, lane_d, 1.4, .20);
        if (lane_free && std::abs(pv.lateral - lane_d) < .05 && std::abs(hrel) < .05) { avoid_done = true; avoid_w.clear(); }
      } else {
        Polyline c = road.center; Polyline ahead; for (auto& q : c) ahead.push_back(q);
        path_w = to_world(pose, ahead);
      }
      plan_stamp = t;
    }
    if (t >= next_steer) {   // 조향 30 Hz
      next_steer += 1. / 30; Reference ref; TrackCmd tc;
      if (ref.build(to_local(pose, path_w)) && geometric_track(ref, std::max(car.v, .05), Pose2{}, nullptr, tc)) kcmd = tc.k;
      k = sm.response(k, kcmd, 1. / 30);
      R.max_k = std::max(R.max_k, std::abs(k));
    }
    // 안전 + 속도 50 Hz
    SafetyInput si; si.now = t; si.pose = pose; si.pose_stamp = t; si.pose_ok = true; si.k = k; si.speed = car.v; si.scan = have_scan ? &scan : nullptr;
    si.path_world = &path_w; si.planner_stamp = plan_stamp; si.v_request = plan.v_cap;
    SafetyResult sr = sup.check(si);
    auto so = spd.update(plan, car.odo, 9., sr.v_allow, sr.brake);
    if (so.brake && !prev_brake) ++R.brakes; prev_brake = so.brake;
    int us = pi.update(so.target, car.v, .02, so.brake);
    double odo0 = car.odo; car.step(us, .02); kinematic_step(pose, k, car.odo - odo0 > 0 ? (car.odo - odo0) / .02 : 0, .02);
    for (auto& b : sc.boxes) { double c = body_clear(pose, b); R.min_clear = std::min(R.min_clear, c); if (c <= 0) R.collided = true; }
    if (std::abs(pose.y) + .09 > EDGE + .02) R.collided = true;   // 도로 이탈
    if (verbose && it % 10 == 0) std::printf("t=%.2f x=%.3f y=%.3f yaw=%.3f v=%.2f k=%.2f mode=%s cap=%.2f(%s) safe=%.2f %s\n", t, pose.x, pose.y, pose.yaw, car.v, k, plan.path_mode.c_str(), plan.v_cap, plan.cap_source.c_str(), sr.v_allow, sr.reason.c_str());
    if (R.collided) break;
    if (pose.x > sc.x_end) { R.passed = true; break; }
  }
  double bd = kInf; for (double l : LANES) bd = std::min(bd, std::abs(pose.y - l));
  R.aligned = R.passed && bd < .05 && std::abs(pose.yaw) < .06;
  R.stopped_safe = !R.passed && !R.collided && car.v < .02;
  R.x = pose.x; R.y = pose.y; R.yaw = pose.yaw; return R;
}

int main(int argc, char** argv) {
  std::vector<Scenario> sc = {
    {"single_center", {{3.0, 0., .15, .15}}, true, 6.0},
    {"single_offset_right", {{3.0, -.15, .15, .2}}, true, 6.0},
    // Run78A 기록 근사 배치 (docs/ANALYSIS_Run78A.md §6): O1 (1.19,-0.21) 진입 시, 이후 전방좌 O2 (d≈0, 폭 0.33), 전방우 O3 (d≈-0.85, 폭 0.27)
    {"run78a_like", {{3.19, -.21, .15, .15}, {4.4, 0., .15, .33}, {4.1, -.85, .15, .27}}, true, 7.0},
    // Run78A 실패 시점(65 s) 상태 근사: 자차 우측 이동 후 정지(d=-0.40), 좌근접 O1 (0.2,+0.18), 전방좌 O2 (1.4,+0.4,폭0.33), 전방우 O3 (1.1,-0.45,폭0.27)
    {"run78a_fail_state", {{.2 + .075, -.22 + .075, .15, .15}, {1.4 + .075, .0, .15, .33}, {1.1 + .075, -.85, .15, .27}}, true, 4.0, -.40},
    {"staggered_3", {{3.0, 0., .15, .2}, {4.8, -.52, .15, .2}, {6.6, .52, .15, .2}}, true, 9.0},
    {"all_lanes_blocked", {{3.0, .52, .15, .45}, {3.0, 0., .15, .45}, {3.0, -.52, .15, .45}}, false, 6.0},
    {"narrow_gaps_only", {{3.0, .45, .15, .5}, {3.0, -.10, .15, .42}, {3.0, -.62, .15, .32}}, false, 6.0},
  };
  int fails = 0; const char* only = argc > 1 ? argv[1] : nullptr;
  for (auto& s : sc) {
    if (only && std::strcmp(only, s.name)) continue;
    Result r = run(s, only != nullptr);
    bool ok = s.expect_pass ? (r.passed && !r.collided && r.aligned) : (!r.collided && r.stopped_safe);
    auto pct = [](std::vector<double> v, double q) { if (v.empty()) return 0.; std::sort(v.begin(), v.end()); return v[size_t(q * (v.size() - 1))]; };
    std::printf("%-20s plan_ms p50 %.2f p95 %.2f max %.2f | 계획간 횡변화 p50 %.3f p95 %.3f max %.3f m\n", s.name, pct(r.plan_ms, .5), pct(r.plan_ms, .95), pct(r.plan_ms, 1), pct(r.dev, .5), pct(r.dev, .95), pct(r.dev, 1));
    std::printf("%-20s %s | passed=%d collided=%d aligned=%d stopped_safe=%d min_clear=%.3f end=(%.2f,%.3f,%.1fdeg) replans=%d brakes=%d no_path_ticks=%d max|k|=%.2f\n",
                s.name, ok ? "PASS" : "FAIL", r.passed, r.collided, r.aligned, r.stopped_safe, r.min_clear, r.x, r.y, r.yaw * 180 / kPi, r.replans, r.brakes, r.no_path_ticks, r.max_k);
    fails += !ok;
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
