// DriveCore 폐루프 합성 시뮬레이터 (테스트 전용). 실주행 노드와 같은 DriveCore 를 그대로 구동한다.
// 도로: 중심선(직선+원호) + 차로 3개(폭 0.52) + 경계선. 인식 모사: BEV 창(x 0.45~1.80, |y|<=1.03) 안의 자차 차로 경계선/중앙.
// LiDAR: 10 Hz, 1° 광선추적(사각 장애물). 카메라 표지판: 10 Hz. 모든 수치는 합성값이며 실차 검증이 아님.
#pragma once
#include <cstdio>
#include <cstring>
#include <functional>
#include <random>
#include "tt02_core/drive_core.hpp"
#include "tt02_core/sim_plant.hpp"

namespace sim {
using namespace tt02;
struct Box { double cx, cy, lx, ly; bool cone = false; };   // cone: 카메라에 'cone' 으로 검출
struct Road {
  Polyline c; std::vector<double> s, h; std::vector<double> lanes{.52, 0., -.52}; double edge = .78;
  void build(const std::vector<std::pair<double, double>>& segs, Pose2 p0 = {-3, 0, 0}) {   // (길이, 곡률)
    c.clear(); s.clear(); h.clear(); Pose2 p = p0; double ss = 0; c.push_back({p.x, p.y}); s.push_back(0); h.push_back(p.yaw);
    for (auto [L, k] : segs) for (double u = 0; u < L - 1e-9; u += .01) { kinematic_step(p, k, 1, .01); ss += .01; c.push_back({p.x, p.y}); s.push_back(ss); h.push_back(p.yaw); }
  }
  Vec2 at(double st, double d) const {
    size_t i = std::min<size_t>(c.size() - 1, size_t(std::max(0., st) / .01));
    return {c[i].x - std::sin(h[i]) * d, c[i].y + std::cos(h[i]) * d};
  }
  Projection proj(Vec2 q) const { return project(c, q); }
};

struct Options {
  double lane_latency = .08, lane_hz = 15, sign_latency = .10, scan_latency = .03;
  bool scan_drop = false; double scan_drop_t = 1e9;      // 이 시각 이후 스캔 중단
  double scan_blind_t = 1e9;                             // 이 시각 이후 스캔은 오지만 반사 없음 (센서 차폐·이상)
  bool motion_drop = false; double motion_drop_t = 1e9;
  double lane_drop_t0 = 1e9, lane_drop_t1 = -1;          // 차선 인식 공백 구간
  double inner_hide_s0 = 1e9, inner_hide_s1 = -1;        // 이 station 구간에서 차선 경계 관측 가림 (코너 blind)
  double crosswalk_s = -1;                               // 정지선 위치 (중심선 station)
  double fork_s = -1;                                    // V(갈림) 꼭짓점 station (표지판 A_way 동반) - 상태머신 흐름 시험용
  double coast_brake = .9, coast_neutral = .5;
  double t_max = 40, s_end = 1e9; bool verbose = false; double y0 = 0; bool cone_cam = true;   // false: 카메라 cone 검출 누락
  std::vector<Box> boxes; double popup_t = -1; Box popup{};   // 갑자기 나타나는 장애물
};
struct Metrics {
  bool collided = false, offroad = false, reached = false; double min_clear = kInf, max_lat_err = 0, t_end = 0; Pose2 end;
  int brakes = 0, stops = 0; double stop_gap = kNaN; std::vector<double> plan_ms, lat_err; std::string last_mode;
  double stopped_t = -1; std::string last_safety; int arc_ticks = 0, hold_ticks = 0; double start_t_ok = 0;
  int approvals = 0, bridges = 0, kept = 0; double max_dk = 0, tv_k = 0, dist = 0;   // 경로 승인 수 / 조향명령 곡률 1틱 최대 변화·총변동 [1/m] / 주행거리
};

inline double body_clear(const Pose2& p, const Box& b) {
  double best = kInf; Footprint f;
  for (double x = -f.rear; x <= f.front + 1e-9; x += .03) for (double y = -f.half; y <= f.half + 1e-9; y += .03) {
    double c = std::cos(p.yaw), s = std::sin(p.yaw); Vec2 q{p.x + c * x - s * y, p.y + s * x + c * y};
    double dx = std::max(0., std::abs(q.x - b.cx) - b.lx / 2), dy = std::max(0., std::abs(q.y - b.cy) - b.ly / 2);
    best = std::min(best, std::hypot(dx, dy));
  }
  return best;
}
inline bool ray_box(Vec2 o, Vec2 d, const Box& b, double& t) {
  double tx0 = (b.cx - b.lx / 2 - o.x) / d.x, tx1 = (b.cx + b.lx / 2 - o.x) / d.x, ty0 = (b.cy - b.ly / 2 - o.y) / d.y, ty1 = (b.cy + b.ly / 2 - o.y) / d.y;
  double tmin = std::max(std::min(tx0, tx1), std::min(ty0, ty1)), tmax = std::min(std::max(tx0, tx1), std::max(ty0, ty1));
  if (tmax < 0 || tmin > tmax) return false;
  t = tmin > 0 ? tmin : tmax; return true;
}

inline Metrics run(const Road& road, DriveConfig cfg, const Options& o, std::function<void(double, const PlanTelemetry&, const ControlTelemetry&, const Pose2&)> hook = nullptr) {
  DriveCore core(cfg); LongPlant car; car.coast = o.coast_neutral; car.brake = o.coast_brake;
  Pose2 pose{road.c[300].x, road.c[300].y + o.y0, road.h[300]}; double k = 0; SteerModel sm; LidarConfig lc; Footprint fp;
  Metrics M; std::vector<Box> boxes = o.boxes; bool popped = false;
  struct Pend { double avail; LaneFrame f; }; std::vector<Pend> lanes; struct PS { double avail; ScanFrame f; }; std::vector<PS> scans;
  struct Hist { double t; Pose2 p; double odo; }; std::vector<Hist> hist;
  double next_lane = 0, next_scan = 0, next_sign = 0, next_plan = 0, next_steer = 0; uint32_t seq = 0, sseq = 0;
  PlanTelemetry pt; ControlTelemetry ct; bool prev_brake = false; int steer_us = 1730; uint32_t last_seq = 0; double last_kc = kNaN;
  for (int it = 0; it * .02 < o.t_max; ++it) {
    double t = it * .02;
    if (o.popup_t >= 0 && t >= o.popup_t && !popped) { boxes.push_back(o.popup); popped = true; }
    hist.push_back({t, pose, car.odo});
    if (!(o.motion_drop && t >= o.motion_drop_t)) core.on_motion({t, pose, car.odo, car.v, k, true});
    // 차선 인식
    if (t >= next_lane) {
      next_lane += 1. / o.lane_hz;
      bool drop = t >= o.lane_drop_t0 && t <= o.lane_drop_t1;
      if (!drop) {
        LaneFrame f; f.stamp = t; f.pose = pose; f.odo = car.odo; f.pose_ok = true; f.seq = ++seq;
        Projection pv = road.proj({pose.x, pose.y}); double bd = kInf, ego = 0;
        for (double l : road.lanes) if (std::abs(pv.lateral - l) < bd) { bd = std::abs(pv.lateral - l); ego = l; }
        auto line = [&](double d) { Polyline out; for (double st = pv.station - .2; st < pv.station + 2.6; st += .02) { Vec2 q = pose.to_local(road.at(st, d)); if (q.x >= .45 && q.x <= 1.8 && std::abs(q.y) <= 1.03) out.push_back(q); } return out; };
        f.center = line(ego);
        bool hide = pv.station >= o.inner_hide_s0 && pv.station <= o.inner_hide_s1;
        f.left = line(ego + .26); f.right = line(ego - .26);
        f.has_left = f.left.size() >= 8 && !(hide && true); f.has_right = f.right.size() >= 8;
        if (hide) { f.has_left = false; f.has_right = false; }
        for (double d : {.78, .26, -.26, -.78}) { Polyline l = line(d); if (l.size() >= 8 && !hide) f.observed.push_back({std::abs(d) > .5 ? 'Y' : 'D', l}); }
        if (o.fork_s > 0) { Vec2 q = pose.to_local(road.at(o.fork_s, ego)); if (q.x >= .45 && q.x <= 1.8) f.fork_x = q.x; }
        if (o.crosswalk_s > 0) { Vec2 q = pose.to_local(road.at(o.crosswalk_s, ego)); if (q.x >= .45 && q.x <= 1.8) { static std::mt19937 rng(7); std::normal_distribution<double> n(0, .01); f.stop_line_x = q.x + n(rng); } }
        if (f.center.size() >= 8) lanes.push_back({t + o.lane_latency, f});
      }
    }
    for (auto itl = lanes.begin(); itl != lanes.end();) { if (itl->avail <= t) { core.on_lane(itl->f); itl = lanes.erase(itl); } else ++itl; }
    // LiDAR
    if (t >= next_scan && !(o.scan_drop && t >= o.scan_drop_t)) {
      next_scan += .1; ScanFrame s; s.stamp = t; s.odo = car.odo;   // 자세는 DriveCore 가 PoseHistory 로 결합
      const bool blind = t >= o.scan_blind_t; s.n_beams = 360; s.n_valid = blind ? 0 : 360;   // [합성] 장애물 없는 광선은 rmax 밖 벽 반사
      Vec2 org{pose.x + lc.lx * std::cos(pose.yaw), pose.y + lc.lx * std::sin(pose.yaw)};
      for (int a = 0; a < 360; ++a) {
        double ang = a * kPi / 180; Vec2 d{std::cos(ang), std::sin(ang)}; double best = lc.rmax, tt;
        for (auto& b : boxes) if (ray_box(org, d, b, tt) && tt < best) best = tt;
        if (best >= lc.rmax || blind) continue;
        Vec2 q = pose.to_local({org.x + d.x * best, org.y + d.y * best});
        if (q.x < lc.roi_x0 || q.x > lc.roi_x1 || q.y < lc.roi_y0 || q.y > lc.roi_y1 || in_self(lc, fp, q)) continue;
        s.pts.push_back(q);
      }
      scans.push_back({t + o.scan_latency, s});
    }
    for (auto its = scans.begin(); its != scans.end();) { if (its->avail <= t) { core.on_scan(its->f); its = scans.erase(its); } else ++its; }
    // 표지판 (장애물, 횡단보도 지면표시)
    if (t >= next_sign) {
      next_sign += .1; SignFrame sf; sf.stamp = t; sf.seq = ++sseq;
      for (auto& b : boxes) {
        if (b.cone) { if (!o.cone_cam) continue; Vec2 q = pose.to_local({b.cx, b.cy}); if (q.x > .30 && q.x < 2.5 && std::abs(q.y) < 1.0) sf.dets.push_back({"cone", .8, q.x, q.y, t}); continue; }
        Vec2 q = pose.to_local({b.cx - b.lx / 2, b.cy}); if (q.x > .45 && q.x < 1.8 && std::abs(q.y) < .9) sf.dets.push_back({"obstacle", .8, q.x, q.y, t}); }
      if (o.fork_s > 0) { Vec2 q = pose.to_local(road.at(o.fork_s - .6, 0)); if (q.x > .3 && q.x <= .9 && std::abs(q.y) < .7) sf.dets.push_back({"A_way", .9, q.x, q.y, t}); }
      if (o.crosswalk_s > 0) { Vec2 q = pose.to_local(road.at(o.crosswalk_s + .25, 0)); if (q.x > 0 && q.x <= 1.25 && std::abs(q.y) < .35) sf.dets.push_back({"crosswalk", .9, q.x, q.y, t}); }
      core.on_signs(sf);
    }
    if (!M.start_t_ok && core.start(t).ok) M.start_t_ok = t;   // 운용자 start: 준비(센서·차선·표지판) 완료 시 수락
    if (t >= next_plan) { next_plan += .05; pt = core.plan_tick(t); M.plan_ms.push_back(pt.ms); M.last_mode = pt.path_mode;
      if (!std::strcmp(pt.source, "arc")) ++M.arc_ticks;
      if (!std::strcmp(pt.source, "hold")) ++M.hold_ticks;
      if (pt.path_seq != last_seq) { ++M.approvals; last_seq = pt.path_seq; }
      if (!std::strcmp(pt.arbiter, "g2_bridge")) ++M.bridges;
      if (!std::strcmp(pt.arbiter, "equivalent_kept")) ++M.kept; }
    if (t >= next_steer) { next_steer += 1. / 30; double kc = 0; steer_us = core.steer_tick(t, &kc); k = sm.curvature(steer_us);
      if (std::isfinite(last_kc) && car.v > .05) { M.max_dk = std::max(M.max_dk, std::abs(kc - last_kc)); M.tv_k += std::abs(kc - last_kc); }
      last_kc = car.v > .05 ? kc : kNaN; }
    int us = core.control_tick(t, &ct);
    if (ct.brake && !prev_brake) ++M.brakes;
    prev_brake = ct.brake;
    double o0 = car.odo; car.step(us, .02); double v = (car.odo - o0) / .02; M.dist += std::abs(car.odo - o0);
    kinematic_step(pose, k, v, .02);
    for (auto& b : boxes) { double c = body_clear(pose, b); M.min_clear = std::min(M.min_clear, c); if (c <= 0) M.collided = true; }
    Projection pr = road.proj({pose.x, pose.y});
    double bd = kInf; for (double l : road.lanes) bd = std::min(bd, std::abs(pr.lateral - l));
    M.lat_err.push_back(bd);
    if (std::abs(pr.lateral) + .09 > road.edge + .02) M.offroad = true;
    if (hook) hook(t, pt, ct, pose);
    if (o.verbose && it % 10 == 0) std::printf("t=%.2f s=%.2f d=%.3f v=%.2f k=%.2f %s/%s/%s src=%s cap=%.2f(%s) vt=%.2f(%s) safe=%s %.2f\n", t, pr.station, pr.lateral, car.v, k, pt.path_mode.c_str(), pt.speed_mode.c_str(), pt.stop_mode.c_str(), pt.source, pt.v_cap, pt.cap_source.c_str(), ct.v_target, ct.speed_source, ct.safety_reason.c_str(), ct.v_allow);
    M.last_safety = ct.safety_reason;
    if (car.v < .005 && M.stopped_t < 0 && t > 1) M.stopped_t = t;
    if (car.v > .02) M.stopped_t = -1;
    if (M.collided || M.offroad) break;
    if (pr.station >= o.s_end) { M.reached = true; break; }
    M.t_end = t;
  }
  M.end = pose; return M;
}
inline double pct(std::vector<double> v, double q) { if (v.empty()) return kNaN; std::sort(v.begin(), v.end()); return v[size_t(q * (v.size() - 1))]; }
}  // namespace sim
