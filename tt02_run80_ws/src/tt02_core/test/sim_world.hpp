// DriveCore 폐루프 합성 시뮬레이터 (테스트 전용). 실주행 노드와 같은 DriveCore 를 그대로 구동한다.
// 도로: 중심선(직선+원호) + 차로 3개(폭 0.52) + 경계선. 인식 모사: BEV 창(x 0.45~1.80, |y|<=1.03) 안의 자차 차로 경계선/중앙.
// LiDAR: 10 Hz, 1° 광선추적(사각 장애물). 카메라 표지판: 10 Hz. 모든 수치는 합성값이며 실차 검증이 아님.
#pragma once
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <functional>
#include <random>
#include "tt02_core/drive_core.hpp"
#include "tt02_core/sim_plant.hpp"

namespace sim {
using namespace tt02;
struct Box { double cx, cy, lx, ly; bool cone = false, pole = false; };   // cone: 카메라에 'cone' 으로 검출, pole: LiDAR 만 (표지판 기둥, 카메라 obstacle 아님)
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
  // 분기·합류 (A=좌 차로, B=우 차로): 단일 차로 도로(lanes {0}, edge .26)에서 사용. br_off(s) = 각 차로 중심 횡위치 크기.
  // br_s0 부터 br_div 동안 0 -> br_D 로 벌어짐(부드러운 3차 보간), br_par 유지, br_conv 동안 0 으로 합류.
  // 두 차로 안쪽 노란선(V)은 br_off >= .26 인 구간에만 존재. 꼭짓점(apex) = 벌어지는 구간에서 br_off = .26 인 지점 (중심선 위).
  double br_s0 = -1, br_div = 1.6, br_par = 2.0, br_conv = 1.6, br_D = .45;
  bool branch() const { return br_s0 >= 0; }
  // 분기 도로 합류 후 2차로 구간 (R3): wide_s 이후 차로 {0(기존), .52(좌측 추가)}, 경계 .78 노랑 / .26 흰 점선 / -.26 노랑
  double wide_s = -1;
  bool wide(double st) const { return branch() && wide_s >= 0 && st >= wide_s; }
  // (R3.1d) 3차로 중앙 차로 갈림 (실차 트랙 형상 [가정 치수]): 3차로(경계 ±.78 노랑, ±.26 흰 점선)에서 중앙 차로에 V 섬.
  //   섬 반폭 isl(s): isl_s0(꼭짓점, 중심선 위) 부터 isl_div 동안 0 -> isl_W(꼭짓점 부근 약 45도), isl_par 유지, isl_conv 동안 0 (역 V 합류).
  //   섬 구간에는 흰 점선 없음. A = 섬 좌측 ~ .78, B = -.78 ~ 섬 우측
  double isl_s0 = -1, isl_div = .30, isl_par = 2.0, isl_conv = .30, isl_W = .26;
  bool island() const { return isl_s0 >= 0; }
  double isl(double st) const {
    if (!island()) return 0;
    auto ss = [](double u) { u = clip(u, 0., 1.); return u * u * (3 - 2 * u); };
    double u = st - isl_s0; if (u <= 0) return 0;
    if (u < isl_div) return isl_W * ss(u / isl_div);
    u -= isl_div; if (u < isl_par) return isl_W;
    u -= isl_par; return u < isl_conv ? isl_W * (1 - ss(u / isl_conv)) : 0;
  }
  double isl_end() const { return isl_s0 + isl_div + isl_par + isl_conv; }
  // (R3.1e) 깔때기 합류 (실차 run80_20261212_023723 형상 [가정 치수]): fun_L > 0 이면 섬 합류부(isl_div+isl_par 이후)부터
  //   외곽 노란선 ±edge 가 fun_L 동안 ±.26 으로 좁아지고 이후 1차로(경계 ±.26 노랑, 흰 점선 없음)
  double flare = -1, flare_length = .65;  // photo-inspired, assumed metres
  double narrow = -1;  // (R4.0i) 3차로 -> 1차로 축소 시작 station (flare_length 동안 외곽선 .78 -> .26, 흰 점선은 시작점에서 끝남)
  bool shaped() const { return flare >= 0 || narrow >= 0; }
  bool divider(double st) const { return flare >= 0 ? st >= flare + flare_length : st < narrow; }
  double fun_L = 0;
  double edge_at(double st) const {
    if (flare>=0) return .26+(edge-.26)*clip((st-flare)/flare_length,0.,1.);
    if (narrow>=0) return .26+(edge-.26)*(1-clip((st-narrow)/flare_length,0.,1.));
    if (!island() || fun_L <= 0) return edge;
    auto ss = [](double u) { u = clip(u, 0., 1.); return u * u * (3 - 2 * u); };
    return edge - (edge - .26) * ss((st - isl_s0 - isl_div - isl_par) / fun_L);
  }
  bool funnel_after(double st) const { return island() && fun_L > 0 && st >= isl_s0 + isl_div + isl_par + fun_L && isl(st) <= 0; }
  std::vector<double> lanes_at(double st) const {
    if (island() && isl(st) > 0) return {(isl(st) + edge_at(st)) / 2, -(isl(st) + edge_at(st)) / 2};
    if (flare>=0 && st<flare+flare_length) return {0.};
    if (narrow>=0 && st>=narrow+flare_length) return {0.};
    if (funnel_after(st)) return {0.};
    return wide(st) ? std::vector<double>{0., .52} : lanes; }
  double br_off(double st) const {
    if (!branch()) return 0;
    auto ss = [](double u) { u = clip(u, 0., 1.); return u * u * (3 - 2 * u); };
    double u = st - br_s0;
    if (u <= 0) return 0;
    if (u < br_div) return br_D * ss(u / br_div);
    u -= br_div; if (u < br_par) return br_D;
    u -= br_par; return br_D * (1 - ss(u / br_conv));
  }
  double apex_s() const { for (double st = br_s0; st < br_s0 + br_div; st += .005) if (br_off(st) >= .26) return st; return kNaN; }
  double merge_s() const { for (double st = br_s0 + br_div + br_par; st < br_s0 + br_div + br_par + br_conv; st += .005) if (br_off(st) < .26) return st; return kNaN; }
};

struct Options {
  // Plant only. Odometry and planner still use nominal PWM calibration.
  int servo_delay_ticks = 0;  // 20 ms/tick
  double backlash = 0, asymmetry = 0;  // curvature deadband, signed gain error
  double lane_latency = .08, lane_hz = 15, sign_latency = .10, scan_latency = .03;
  bool scan_drop = false; double scan_drop_t = 1e9;      // 이 시각 이후 스캔 중단
  int missing_half_deg = -1;  // front sector dropout after 2 s, other beams still valid
  double scan_blind_t = 1e9;                             // 이 시각 이후 스캔은 오지만 반사 없음 (센서 차폐·이상)
  bool motion_drop = false; double motion_drop_t = 1e9;
  double lane_drop_t0 = 1e9, lane_drop_t1 = -1;          // 차선 인식 공백 구간
  double inner_hide_s0 = 1e9, inner_hide_s1 = -1;        // 이 station 구간에서 차선 경계 관측 가림 (코너 blind)
  double crosswalk_s = -1;                               // 정지선 위치 (중심선 station)
  double fork_s = -1;                                    // V(갈림) 꼭짓점 station (표지판 동반). 분기 도로는 road.apex_s()
  char fork_sign = 'A'; double sign_t0 = 0, sign_ds = -.6;   // 갈림길 표지판 'A'/'B'/0(없음), 이 시각 이후에만 검출, 위치 = fork_s + sign_ds
  double sign_x0 = .3, sign_x1 = .9;                     // (R3.1h) 표지판 검출 차량좌표 x 범위 [m]
  double sign_flip_s0 = 1e9, sign_flip_s1 = -1;          // (R3.1h) 차량 station 이 이 구간이면 표지판을 반대 방향으로 오검출
  double isl_hide_s0 = 1e9, isl_hide_s1 = -1;            // (R3.1h) 차량 station 이 이 구간이면 섬 경계(V 다리) 미관측 (부분 유실)
  int side_hide = 0; double side_hide_s0 = 1e9, side_hide_s1 = -1;   // (R3.1i) 섬 도로: 이 station 구간에서 바깥 경계선 하나(+1 왼쪽 +edge / -1 오른쪽 -edge) 미검출.
                                                                    //   경계선 선택은 남은 선 중에서, 한쪽만 있으면 중심선 = 그 선 -+ 차로폭/2 (인식기 단일선 출력 'L'/'R' 모사)
  double obstacle_det_dy = 0;                            // 카메라 obstacle 지면점 횡오차 [m] (투영 오차·오검출 모사)
  double obstacle_cam_x1 = 1e9;                         // (R3.1g) 차량 x 가 이 값 이상이면 카메라 obstacle 미검출 (검출 중단·지연 모사)
  // 측정 오차 (R2-E): 오도메트리 추정 자세 = 곡률 적분(곡률 배율 오차 + 주행거리당 방향 편류) / 차선 프레임 강체 잡음 / 스캔 시각 오차
  double yaw_drift = 0, k_scale_err = 0, odo_scale = 1;  // [rad/m], 곡률 배율 오차, 주행거리 배율
  double lane_noise = 0, lane_noise_h = 0, lane_jitter = 0;   // 차선 프레임 횡 이동 σ [m], 회전 σ [rad] (x=0.9 m 기준), 점 잡음 σ [m]
  double scan_stamp_err = 0;                             // 스캔 시각 기록 오차 [s] (+: 실제보다 늦게 기록)
  bool lane_colors = false;                              // 차로 경계 색(노랑/흰 점선) 보고 (false: 미상 -1, 기존 시험 조건)
  bool occlude = false;                                  // (R4.0i) 상자 뒤 도색 미관측 (카메라 위치 = 차량 x .10 [가정], 상자 높이 무한 가정)
  double hide_dash_s1 = -1;                              // 이 station 전까지 흰 점선 관측 없음 (장애물 구간 입구: 점선 미관측)
  double hide_yellow_s0 = 1e9, hide_yellow_s1 = -1;    // (R4.1) 이 station 구간에서 노란 외곽선 관측 없음 (흰 점선만 남는 상황)
  double coast_brake = .9, coast_neutral = .5;
  double t_max = 40, s_end = 1e9; bool verbose = false; double y0 = 0, yaw0 = 0; bool cone_cam = true;   // yaw0: (R3.1j) 초기 방위 편차 [rad]. cone_cam false: 카메라 cone 검출 누락
  std::vector<Box> boxes; double popup_t = -1; Box popup{};   // 갑자기 나타나는 장애물
};
struct Metrics {
  bool collided = false, offroad = false, reached = false; double min_clear = kInf, max_lat_err = 0, t_end = 0; Pose2 end;
  int brakes = 0, stops = 0; double stop_gap = kNaN; std::vector<double> plan_ms, lat_err; std::string last_mode;
  double stopped_t = -1; std::string last_safety; int arc_ticks = 0, hold_ticks = 0; double start_t_ok = 0;
  int approvals = 0, bridges = 0, kept = 0; double max_dk = 0, tv_k = 0, dist = 0;
  int path_pub = 0, path_bad = 0;
  int rejected = 0, rejected_stop = 0, g2_kept = 0, keeps = 0;
  double popup_resp = -1;   // 갑자기 나타난 장애물 이후 기존 경로 유지를 처음 중단한(재계획·정지) 시각까지 [s]   // TrajectoryPlanner: 신규 경로 검증 실패(기존 유지/정지), G2 실패 후 기존 유지, 미션 keep   // DriveState path_x/y 게시용 경로: 게시 틱 / 첫 점이 차량 근처(|x|<=.6, |y|<=.4 m)가 아닌 틱   // 경로 승인 수 / 조향명령 곡률 1틱 최대 변화·총변동 [1/m] / 주행거리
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
  Pose2 pose{road.c[300].x, road.c[300].y + o.y0, road.h[300] + o.yaw0}; double k = 0; SteerModel sm; LidarConfig lc; Footprint fp;
  Metrics M; std::vector<Box> boxes = o.boxes; bool popped = false;
  struct Pend { double avail; LaneFrame f; }; std::vector<Pend> lanes; struct PS { double avail; ScanFrame f; }; std::vector<PS> scans;
  struct Hist { double t; Pose2 p; double odo; }; std::vector<Hist> hist;
  double next_lane = 0, next_scan = 0, next_sign = 0, next_plan = 0, next_steer = 0; uint32_t seq = 0, sseq = 0;
  std::vector<double> delayed(o.servo_delay_ticks+1,0.);
  double physical_k = 0;
  PlanTelemetry pt; ControlTelemetry ct; bool prev_brake = false; int steer_us = 1730; uint32_t last_seq = 0; double last_kc = kNaN;
  Pose2 est = pose; std::mt19937 nrng(11); std::normal_distribution<double> N01(0, 1);   // est: 코어가 받는 추정 자세 (오차 없으면 pose 와 동일)
  double dbg_t = -1;   // SIM_DBG: 계획 주기별 진단 출력 (verbose 시험 전용)
  for (int it = 0; it * .02 < o.t_max; ++it) {
    double t = it * .02;
    if (o.popup_t >= 0 && t >= o.popup_t && !popped) { boxes.push_back(o.popup); popped = true; }
    hist.push_back({t, pose, car.odo});
    if (!(o.motion_drop && t >= o.motion_drop_t)) core.on_motion({t, est, car.odo * o.odo_scale, car.v * o.odo_scale, k, true});
    // 차선 인식
    if (t >= next_lane) {
      next_lane += 1. / o.lane_hz;
      bool drop = t >= o.lane_drop_t0 && t <= o.lane_drop_t1;
      if (!drop) {
        LaneFrame f; f.stamp = t; f.pose = est; f.odo = car.odo * o.odo_scale; f.pose_ok = true; f.seq = ++seq;
        Projection pv = road.proj({pose.x, pose.y}); double bd = kInf, ego = 0;
        for (double l : road.lanes_at(pv.station)) if (std::abs(pv.lateral - l) < bd) { bd = std::abs(pv.lateral - l); ego = l; }
        auto hidden = [&](Vec2 q) {   // (R4.0i) 카메라에서 도색 점까지 시선이 상자에 막힘
          if (!o.occlude) return false;
          const Vec2 cam = pose.to_world({.10, 0}), w = pose.to_world(q), d = w - cam; const double L = norm(d); double tt;
          for (auto& b : boxes) if (!b.cone && ray_box(cam, d * (1 / L), b, tt) && tt < L) return true;
          return false; };
        auto center_f = [&](std::function<double(double)> d) { Polyline out;   // 중심선은 가림 없음 (인식기 단일선 오프셋 출력 모사)
          for (double st = pv.station - .2; st < pv.station + 2.6; st += .02) { Vec2 q = pose.to_local(road.at(st, d(st)));
            if (q.x >= .45 && q.x <= 1.8 && std::abs(q.y) <= 1.03) out.push_back(q); } return out; };
        // d(st): 횡위치 함수, ok(st): 그 station 에 선이 실제로 있는지
        auto line_f = [&](std::function<double(double)> d, std::function<bool(double)> ok) { Polyline out;
          for (double st = pv.station - .2; st < pv.station + 2.6; st += .02) { if (!ok(st)) continue; Vec2 q = pose.to_local(road.at(st, d(st)));
            if (q.x >= .45 && q.x <= 1.8 && std::abs(q.y) <= 1.03 && !hidden(q)) out.push_back(q); } return out; };
        auto all = [](double) { return true; };
        auto line = [&](double d) { return line_f([d](double) { return d; }, all); };
        bool hide = pv.station >= o.inner_hide_s0 && pv.station <= o.inner_hide_s1;
        if (road.island()) {   // (R3.1d) 3차로 중앙 차로 갈림: 경계선 = 차량 기준 가장 가까운 좌우 선 (인식기 pick 모사)
          struct L { std::function<double(double)> d; std::function<bool(double)> ok; bool yellow; };
          const bool isl_hidden = pv.station >= o.isl_hide_s0 && pv.station <= o.isl_hide_s1;
          auto isl_on = [&](double st) { return road.isl(st) > 0 && !isl_hidden; };
          auto dash_ok = [&](double st) { return road.isl(st) <= 0 && !(road.fun_L > 0 && st > road.isl_s0); };   // 깔때기: 섬 이후 흰 점선 없음
          std::vector<L> ls{{[&](double st) { return road.edge_at(st); }, all, true}, {[&](double st) { return -road.edge_at(st); }, all, true},
                            {[](double) { return .26; }, dash_ok, false}, {[](double) { return -.26; }, dash_ok, false},
                            {[&](double st) { return road.isl(st); }, isl_on, true}, {[&](double st) { return -road.isl(st); }, isl_on, true}};
          const double sr = pv.station + .6; int li = -1, ri = -1;
          const bool sh = o.side_hide && pv.station >= o.side_hide_s0 && pv.station <= o.side_hide_s1; const int hid = !sh ? -1 : o.side_hide > 0 ? 0 : 1;
          for (int i = 0; i < int(ls.size()); ++i) { if (i == hid) continue; double st = ls[i].ok(sr) ? sr : ls[i].ok(pv.station + .3) ? pv.station + .3 : kNaN;
            if (!std::isfinite(st)) continue;
            double y = ls[i].d(st) - pv.lateral;
            if (y > 0 && (li < 0 || y < ls[li].d(ls[li].ok(sr) ? sr : pv.station + .3) - pv.lateral)) li = i;
            if (y < 0 && (ri < 0 || y > ls[ri].d(ls[ri].ok(sr) ? sr : pv.station + .3) - pv.lateral)) ri = i; }
          if (li >= 0) { f.left = line_f(ls[li].d, ls[li].ok); f.left_yellow = ls[li].yellow; }
          if (ri >= 0) { f.right = line_f(ls[ri].d, ls[ri].ok); f.right_yellow = ls[ri].yellow; }
          if (li >= 0 && ri >= 0) f.center = line_f([&](double st) { return (ls[li].d(st) + ls[ri].d(st)) / 2; }, [&](double st) { return ls[li].ok(st) && ls[ri].ok(st); });
          // (R3.1i) 한쪽 선만 선택되면 중심선 = 그 선 -+ 차로폭/2 (인식기 lane_extractor 단일선 출력 'L'/'R' 과 같은 동작)
          else if (ri >= 0) f.center = line_f([&](double st) { return ls[ri].d(st) + .26; }, ls[ri].ok);
          else if (li >= 0) f.center = line_f([&](double st) { return ls[li].d(st) - .26; }, ls[li].ok);
          for (int i = 0; i < 4; ++i) { if (i == hid) continue; Polyline l = line_f(ls[i].d, ls[i].ok); if (l.size() >= 8) f.observed.push_back({ls[i].yellow ? 'Y' : 'D', l}); }
          // V 섬 노란선: 꼭짓점(최소 x)에서 두 다리가 이어진 한 선 (실차 인식 출력 형태). 합류부 역 V 는 좌우 별도 선
          Polyline lv = line_f(ls[4].d, isl_on), rv = line_f(ls[5].d, isl_on);
          // (R3.1e) 깔때기 형상: 섬 경계선을 섬 끝까지 한 선으로 출력 (실차 run80_20261212_023723 인식 출력 형태)
          const double fork_end = road.fun_L > 0 ? kInf : road.isl_s0 + road.isl_div + road.isl_par;
          auto fork_part = [&](const Polyline& l) { Polyline o; for (auto& q : l) if (road.proj(pose.to_world(q)).station < fork_end) o.push_back(q); return o; };
          Polyline lf = fork_part(lv), rf = fork_part(rv);
          if (lf.size() >= 4 && rf.size() >= 4 && road.proj(pose.to_world(lf.front())).station <= road.isl_s0 + .05) { Polyline v(lf.rbegin(), lf.rend()); v.insert(v.end(), rf.begin(), rf.end()); if (v.size() >= 8) f.observed.push_back({'Y', v}); }
          else { if (lf.size() >= 8) f.observed.push_back({'Y', lf}); if (rf.size() >= 8) f.observed.push_back({'Y', rf}); }
          auto merge_part = [&](const Polyline& l) { Polyline o; for (auto& q : l) if (road.proj(pose.to_world(q)).station >= fork_end) o.push_back(q); return o; };
          for (const Polyline& l : {merge_part(lv), merge_part(rv)}) if (l.size() >= 8) f.observed.push_back({'Y', l});
        } else if (road.wide(pv.station)) {   // 합류 후 2차로: 경계 .78 Y / .26 D / -.26 Y
          f.center = line(ego); f.left = line(ego + .26); f.right = line(ego - .26);
          for (double d : {.78, .26, -.26}) { Polyline l = line(d); bool dash = d == .26;
            if (l.size() >= 8 && !hide) f.observed.push_back({dash ? 'D' : 'Y', l}); }
          if (o.lane_colors) { f.left_yellow = ego + .26 > .5 ? 1 : 0; f.right_yellow = ego - .26 < 0 ? 1 : 0; }
        } else if (road.shaped()) {
          // Two exterior lines diverge (flare) or converge (narrow), the road heading stays unchanged.
          std::function<double(double)> bnd[2];   // (R4.0i) 중심선 = 인식한 좌우 경계선의 중점 (축소부에서 차로가 합쳐짐)
          for (int side : {1, -1}) {
            auto edge = line_f([&](double st) { return side * road.edge_at(st); }, all);
            auto divider = line_f([&](double) { return side * .26; }, [&](double st) { return road.divider(st); });
            if (edge.size() >= 8) f.observed.push_back({'Y', edge});
            if (divider.size() >= 8) f.observed.push_back({'D', divider});
            const bool dash = road.divider(pv.station) && std::abs(ego + side * .26) < .50;
            (side > 0 ? f.left : f.right) = dash ? line(ego + side * .26) : edge;
            (side > 0 ? f.left_yellow : f.right_yellow) = !dash;
            const double e = ego + side * .26;
            bnd[side > 0] = dash ? std::function<double(double)>([e](double) { return e; })
                                 : std::function<double(double)>([&road, side](double st) { return side * road.edge_at(st); });
          }
          f.center = center_f([&](double st) { return (bnd[0](st) + bnd[1](st)) / 2; });
        } else if (!road.branch()) {
          f.center = line(ego);
          f.left = line(ego + .26); f.right = line(ego - .26);
          for (double d : {.78, .26, -.26, -.78}) { Polyline l = line(d); bool dash = std::abs(d) < .5;
            const bool no_yellow = !dash && pv.station >= o.hide_yellow_s0 && pv.station < o.hide_yellow_s1;
            if (l.size() >= 8 && !hide && !no_yellow && !(dash && pv.station < o.hide_dash_s1)) f.observed.push_back({dash ? 'D' : 'Y', l}); }
        } else {  // 분기 도로: 꼭짓점 전·합류 후 = 넓어진 단일 차로, 두 차로 구간 = 자차가 있는 차로(A/B)
          const double off = road.br_off(pv.station), apex = road.apex_s();
          auto vline = [&](double st) { return road.br_off(st) >= .26; };
          auto Ao = [&](double st) { return road.br_off(st) + .26; }; auto Ai = [&](double st) { return road.br_off(st) - .26; };
          auto Bo = [&](double st) { return -road.br_off(st) - .26; }; auto Bi = [&](double st) { return -road.br_off(st) + .26; };
          if (off >= .26) {
            const bool a = pv.lateral >= 0;
            f.center = line_f([&](double st) { return a ? road.br_off(st) : -road.br_off(st); }, all);
            f.left = a ? line_f(Ao, all) : line_f(Bi, vline); f.right = a ? line_f(Ai, vline) : line_f(Bo, all);
          } else {
            f.center = line_f([](double) { return 0.; }, [&](double st) { return !(st >= apex && vline(st)); });   // 중심선은 V 꼭짓점에서 끝남
            f.left = line_f(Ao, all); f.right = line_f(Bo, all);
          }
          { Polyline l = line_f(Ao, all); if (l.size() >= 8) f.observed.push_back({'Y', l}); }
          { Polyline l = line_f(Bo, all); if (l.size() >= 8) f.observed.push_back({'Y', l}); }
          { Polyline l = line_f(Ai, vline); if (l.size() >= 8) f.observed.push_back({'Y', l}); }
          { Polyline l = line_f(Bi, vline); if (l.size() >= 8) f.observed.push_back({'Y', l}); }
        }
        f.has_left = f.left.size() >= 8; f.has_right = f.right.size() >= 8;
        if (hide) { f.has_left = false; f.has_right = false; }
        if (o.lane_colors && !road.shaped() && !road.branch() && !road.island()) { f.left_yellow = std::abs(ego + .26) > .5 ? 1 : 0; f.right_yellow = std::abs(ego - .26) > .5 ? 1 : 0; }   // 차로 경계 색 (인식기 yellow 판정 모사). (R3.1i) 섬 도로는 위에서 선택한 선의 실제 색 사용 (3차로 공식은 합류 후 1차로 노란 경계를 흰선으로 잘못 보고)
        if (o.lane_noise > 0 || o.lane_noise_h > 0 || o.lane_jitter > 0) {   // 프레임 단위 강체 잡음 (BEV 투영·피치) + 점 잡음
          double dy = o.lane_noise * N01(nrng), dh = o.lane_noise_h * N01(nrng), c = std::cos(dh), sn = std::sin(dh);
          auto tf = [&](Polyline& l) { for (auto& q : l) { double x = q.x - .9, y = q.y; q = {.9 + c * x - sn * y + o.lane_jitter * N01(nrng), sn * x + c * y + dy + o.lane_jitter * N01(nrng)}; } };
          tf(f.center); tf(f.left); tf(f.right); for (auto& ob : f.observed) tf(ob.xy);
        }
        if (o.fork_s > 0 && pv.station < o.fork_s) { Vec2 q = pose.to_local(road.at(o.fork_s, road.branch() || road.island() ? 0. : ego)); if (q.x >= .45 && q.x <= 1.8) f.fork_x = q.x; }
        if (o.crosswalk_s > 0) { Vec2 q = pose.to_local(road.at(o.crosswalk_s, ego)); if (q.x >= .45 && q.x <= 1.8) { static std::mt19937 rng(7); std::normal_distribution<double> n(0, .01); f.stop_line_x = q.x + n(rng); } }
        if (f.center.size() >= 8 || f.has_left || f.has_right) lanes.push_back({t + o.lane_latency, f});   // 중심선이 끊겨도(V 꼭짓점) 경계선 관측이면 게시
      }
    }
    for (auto itl = lanes.begin(); itl != lanes.end();) { if (itl->avail <= t) { core.on_lane(itl->f); itl = lanes.erase(itl); } else ++itl; }
    // LiDAR
    if (t >= next_scan && !(o.scan_drop && t >= o.scan_drop_t)) {
      next_scan += .1; ScanFrame s; s.stamp = t + o.scan_stamp_err; s.odo = car.odo * o.odo_scale;   // 자세는 DriveCore 가 PoseHistory 로 결합
      const bool blind = t >= o.scan_blind_t; s.n_beams = 360; s.n_valid = blind ? 0 : 360;   // [합성] 장애물 없는 광선은 rmax 밖 벽 반사
      s.first_angle = -pose.yaw; s.angle_step = kPi/180; s.origin = {lc.lx,0};
      s.rays.resize(360);
      Vec2 org{pose.x + lc.lx * std::cos(pose.yaw), pose.y + lc.lx * std::sin(pose.yaw)};
      for (int a = 0; a < 360; ++a) {
        double ang = a * kPi / 180; Vec2 d{std::cos(ang), std::sin(ang)}; double best = lc.rmax, tt;
        for (auto& b : boxes) if (ray_box(org, d, b, tt) && tt < best) best = tt;
        if (!blind && t >= 2 && std::abs(wrap(ang-pose.yaw))*180/kPi <= o.missing_half_deg+.01) {
          --s.n_valid;
          continue;
        }
        s.rays[a] = blind ? 0 : best;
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
        if (b.pole) continue;
        if (b.cone) { if (!o.cone_cam) continue; Vec2 q = pose.to_local({b.cx, b.cy}); if (q.x > .30 && q.x < 2.5 && std::abs(q.y) < 1.0) sf.dets.push_back({"cone", .8, q.x, q.y, t}); continue; }
        if (pose.x >= o.obstacle_cam_x1) continue;
        Vec2 q = pose.to_local({b.cx - b.lx / 2, b.cy + o.obstacle_det_dy}); if (q.x > .45 && q.x < 1.8 && std::abs(q.y) < .9) sf.dets.push_back({"obstacle", .8, q.x, q.y, t}); }
      if (o.fork_s > 0 && o.fork_sign && t >= o.sign_t0) { Vec2 q = pose.to_local(road.at(o.fork_s + o.sign_ds, 0));
        const double sv = road.proj({pose.x, pose.y}).station; const bool flip = sv >= o.sign_flip_s0 && sv <= o.sign_flip_s1;
        if (q.x > o.sign_x0 && q.x <= o.sign_x1 && std::abs(q.y) < .7) sf.dets.push_back({(o.fork_sign == 'A') != flip ? "A_way" : "B_way", .9, q.x, q.y, t}); }
      if (o.crosswalk_s > 0) { Vec2 q = pose.to_local(road.at(o.crosswalk_s + .25, 0)); if (q.x > 0 && q.x <= 1.25 && std::abs(q.y) < .35) sf.dets.push_back({"crosswalk", .9, q.x, q.y, t}); }
      core.on_signs(sf);
    }
    if (!M.start_t_ok && core.start(t).ok) M.start_t_ok = t;   // 운용자 start: 준비(센서·차선·표지판) 완료 시 수락
    if (t >= next_plan) { next_plan += .05; pt = core.plan_tick(t); M.plan_ms.push_back(pt.ms); M.last_mode = pt.path_mode;
      if (!std::strcmp(pt.source, "arc")) ++M.arc_ticks;
      if (!std::strcmp(pt.source, "hold")) ++M.hold_ticks;
      if (pt.path_seq != last_seq) { ++M.approvals; last_seq = pt.path_seq; }
      if (pt.path_ok && pt.path.size() > 1) { ++M.path_pub; if (std::abs(pt.path[0].x) > .6 || std::abs(pt.path[0].y) > .4) ++M.path_bad; }
      if (!std::strcmp(pt.arbiter, "g2_bridge")) ++M.bridges;
      if (!std::strcmp(pt.arbiter, "equivalent_kept")) ++M.kept;
      if (!std::strncmp(pt.arbiter, "new_rejected", 12)) { ++M.rejected; if (!std::strcmp(pt.arbiter, "new_rejected_stop")) ++M.rejected_stop; }
      if (!std::strcmp(pt.arbiter, "g2_fail_kept")) ++M.g2_kept;
      if (!std::strcmp(pt.arbiter, "keep")) ++M.keeps;
      if (popped && M.popup_resp < 0 && std::strcmp(pt.arbiter, "keep") && std::strcmp(pt.arbiter, "equivalent_kept") && std::strcmp(pt.arbiter, "g2_fail_kept"))
        M.popup_resp = t - o.popup_t; }
    if (t >= next_steer) { next_steer += 1. / 30; double kc = 0; steer_us = core.steer_tick(t, &kc); k = sm.curvature(steer_us);
      if (std::isfinite(last_kc) && car.v > .05) { M.max_dk = std::max(M.max_dk, std::abs(kc - last_kc)); M.tv_k += std::abs(kc - last_kc); }
      last_kc = car.v > .05 ? kc : kNaN; }
    int us = core.control_tick(t, &ct);
    if (ct.brake && !prev_brake) ++M.brakes;
    prev_brake = ct.brake;
    double o0 = car.odo; car.step(us, .02); double v = (car.odo - o0) / .02; M.dist += std::abs(car.odo - o0);
    delayed[it % delayed.size()] = k;
    double requested = delayed[(it+1) % delayed.size()];
    requested *= 1 + (requested > 0 ? o.asymmetry : -o.asymmetry);
    physical_k = clip(physical_k, requested-o.backlash, requested+o.backlash);
    kinematic_step(pose, physical_k, v, .02);
    kinematic_step(est, k * (1 + o.k_scale_err), v * o.odo_scale, .02); est.yaw += o.yaw_drift * std::abs(v * .02);   // 추정 자세: 곡률 적분 (IMU 없음)
    for (auto& b : boxes) { double c = body_clear(pose, b); M.min_clear = std::min(M.min_clear, c); if (c <= 0) M.collided = true; }
    Projection pr = road.proj({pose.x, pose.y});
    double bd = kInf; for (double l : road.lanes_at(pr.station)) bd = std::min(bd, std::abs(pr.lateral - l));
    if (road.island()) { const double wi = road.isl(pr.station);   // (R3.1d) 외곽 / V 섬 침범
      if (std::abs(pr.lateral) + .09 > road.edge_at(pr.station) + .02 || (wi > 0 && std::abs(pr.lateral) - .09 < wi - .02)) M.offroad = true; }
    else if (road.wide(pr.station)) { if (pr.lateral + .09 > .78 + .02 || pr.lateral - .09 < -.26 - .02) M.offroad = true; }
    else if (road.branch()) { double off = road.br_off(pr.station); bd = std::min({std::abs(pr.lateral), std::abs(pr.lateral - off), std::abs(pr.lateral + off)});
      if (std::abs(pr.lateral) + .09 > off + .26 + .02 || (off >= .26 && std::abs(pr.lateral) - .09 < off - .26 - .02)) M.offroad = true;
    }  // 바깥 경계 / V 안쪽
    else if (road.shaped()) {
      for (double x : {-cfg.fp.rear, cfg.fp.front})
        for (double y : {-cfg.fp.half, cfg.fp.half}) {
          auto corner = road.proj(pose.to_world({x, y}));
          if (std::abs(corner.lateral) > road.edge_at(corner.station) + .02) M.offroad = true;
        }
    } else if (std::abs(pr.lateral) + .09 > road.edge + .02)
      M.offroad = true;
    M.lat_err.push_back(bd);
    if (hook) hook(t, pt, ct, pose);
    if (o.verbose && it % 10 == 0) std::printf("t=%.2f s=%.2f d=%.3f v=%.2f k=%.2f %s/%s/%s src=%s cap=%.2f(%s) vt=%.2f(%s) safe=%s %.2f\n", t, pr.station, pr.lateral, car.v, k, pt.path_mode.c_str(), pt.speed_mode.c_str(), pt.stop_mode.c_str(), pt.source, pt.v_cap, pt.cap_source.c_str(), ct.v_target, ct.speed_source, ct.safety_reason.c_str(), ct.v_allow);
    if (o.verbose && std::getenv("SIM_DBG") && pt.t != dbg_t) { dbg_t = pt.t; std::printf("  [%.2f] %s arb=%s rej=%s info=%s av=%s pb=%d/%.2f cs=%s/%d\n", t, pt.path_mode.c_str(), pt.arbiter, pt.arb_reject, pt.info.c_str(), pt.avoid_reason.c_str(), (int)pt.path_blocked, pt.path_block_s, pt.corner_status.c_str(), pt.corner_dir); }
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
