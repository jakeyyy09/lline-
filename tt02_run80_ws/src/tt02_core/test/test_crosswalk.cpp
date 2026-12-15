// 횡단보도 정지 폐루프 (합성 시뮬레이션): 정지선 미션 모듈 StopLineMission 단독(20 Hz) + 속도계획/속도PI(50 Hz) + 근사 종방향 모델.
// 정지선 관측: 15 Hz, BEV 0.45~1.80 m, 잡음 sd 0.01 m, 촬영->미션 지연 0.10~0.25 s.
// run80 : 촬영시각 odo 로 관측 고정 + 제어주기마다 남은거리 갱신 + 단일 연속 프로파일
#include <cstdio>
#include <random>
#include "tt02_core/missions.hpp"
#include "tt02_core/sim_plant.hpp"
#include "tt02_core/speed_control.hpp"
#include "tt02_core/speed_planner.hpp"
using namespace tt02;

struct Res { double gap; int brakes, zero_before, accel_events; double t_stop; };
static double g_brake = .9, g_coast = .5;
static Res run(bool legacy, double line_world, double v0, unsigned seed, double lat_lo, double lat_hi, bool verbose = false) {
  DriveConfig dc; dc.mission.start_state = "LANE"; dc.mission.v_cruise = .5; dc.mission.crosswalk_margin = .05;  // historical 5 cm regression fixture
  const MissionConfig& cfg = dc.mission;
  MissionBoard board(cfg); StopLineMission stop(dc); SpeedPlanner sp; sp.decel = cfg.stop_profile_decel; sp.creep = cfg.v_creep; sp.coast = cfg.stop_coast_m;
  SpeedPI pi; LongPlant car; car.v = v0; car.brake = g_brake; car.coast = g_coast;
  std::mt19937 rng(seed); std::normal_distribution<double> noise(0, .01); std::uniform_real_distribution<double> lat(lat_lo, lat_hi);
  struct Obs { double t_avail, x, odo; }; std::vector<Obs> q;
  MissionPlan plan; double next_frame = 0, next_mission = 0; int brakes = 0; bool prev_brake = false; int zero_before = 0, accel = 0; double last_target = 1, t_stop = -1;
  double legacy_x = kNaN; bool cross_sent = false; double prev_tgt = 1e9; bool released = false;
  for (int i = 0; i < 50 * 40; ++i) {
    double t = i * .02;
    if (t >= next_frame) {   // 카메라 프레임
      next_frame += 1. / 15; double x = line_world - car.odo;
      if (x >= .45 && x <= 1.80) q.push_back({t + lat(rng), x + noise(rng), car.odo});
      else q.push_back({t + lat(rng), kNaN, car.odo});
    }
    if (t >= next_mission) {
      next_mission += .05;
      PlanContext ctx; ctx.t = t; ctx.odo = car.odo; ctx.speed = car.v;
      // 횡단보도 표지(지면): 정지선 1.25 m 앞에서 인식 (매 주기 새 표지판 프레임)
      std::vector<Detection> dets; double cw = line_world + .25 - car.odo;
      if (cw <= 1.25 && cw > 0 && !cross_sent) dets.push_back({"crosswalk", .9, cw, 0, t});
      board.cues.update(t, &dets);
      // 도착한 관측 (촬영 시각 odo 와 함께)
      LaneFrame lf; bool have = false;
      for (auto it = q.begin(); it != q.end();) {
        if (it->t_avail <= t) { if (std::isfinite(it->x)) { lf.stop_line_x = it->x; lf.odo = it->odo; legacy_x = it->x; have = true; } it = q.erase(it); } else ++it;
      }
      if (legacy) { lf.stop_line_x = legacy_x; lf.odo = car.odo; have = true; }   // 최신 관측값을 현재 odo 와 짝지음
      if (have) ctx.new_lane = &lf;
      plan = MissionPlan{}; plan.path = PathRequest::Lane; plan.v_cap = cfg.v_cruise; plan.cap_source = "cruise";
      stop.update(ctx, board, plan); board.stop_pending = stop.mode() != "NONE"; plan.stop_mode = stop.mode();
      if (stop.tracker().locked()) cross_sent = true;
      if (plan.stop_mode == "NONE" && cross_sent && t_stop > 0) released = true;
    }
    MissionPlan use = plan;
    double odo_for_plan = car.odo;
    if (legacy && use.stop.active && !use.stop.hold) {   // 남은거리는 미션 tick 에서만 갱신 (샘플-홀드)
      static double held_odo = 0; static double held_t = -1;
      if (std::abs(t - (next_mission - .05)) < 1e-9 || held_t < 0) { held_odo = car.odo; held_t = t; }
      odo_for_plan = held_odo;
    }
    auto o = sp.update(use, odo_for_plan, 9, 9, false);
    if (o.brake && !prev_brake) ++brakes; prev_brake = o.brake;
    if (o.target > prev_tgt + 1e-6 && !released && t_stop < 0 && prev_tgt < .2) ++accel;
    prev_tgt = o.target;
    if (o.target == 0 && t_stop < 0 && plan.stop_mode == "STOPPING" && o.source != std::string("stop_reached")) ++zero_before;
    int us = pi.update(o.target, car.v, .02, o.brake, car.odo);
    car.step(us, .02);
    if (t_stop < 0 && plan.stop_mode == "CHECK") t_stop = t;
    if (verbose && i % 5 == 0 && t > 0) std::printf("%.2f odo=%.3f v=%.3f tgt=%.3f br=%d us=%d mode=%s rem=%.3f\n", t, car.odo, car.v, o.target, o.brake, us, plan.stop_mode.c_str(), o.stop_rem);
    if (released && t - t_stop > 1) break;
  }
  (void)last_target;
  return {line_world - (car.odo + cfg.stop_ref_x), brakes, zero_before, accel, t_stop};
}
int main(int argc, char** argv) {
  bool verbose = argc > 1;
  int fail = 0;
  for (int scen = 0; scen < 2; ++scen) {
    int legacy = 0;
    if (scen == 0) { g_brake = .9; g_coast = .5; } else { g_brake = g_coast = .12 * .12 / (2 * .03); }
    std::vector<double> gaps; int multi = 0, acc = 0, nostop = 0;
    for (unsigned s = 0; s < 200; ++s) {
      double v0 = .25 + .25 * (s % 3) / 2.;   // 0.25/0.375/0.5 m/s
      Res r = run(legacy, 3.0 + .1 * (s % 7), v0, s, .10, .25, verbose && s == (unsigned)atoi(argv[1]));
      if (r.t_stop < 0) { ++nostop; std::printf("  nostop seed %u v0 %.3f gap %.3f\n", s, v0, r.gap); }
      if (r.brakes > 1 || r.accel_events) std::printf("  seed %u v0 %.3f brakes %d accel %d gap %.3f\n", s, v0, r.brakes, r.accel_events, r.gap);
      gaps.push_back(r.gap); multi += r.brakes > 1; acc += r.accel_events > 0;
    }
    std::sort(gaps.begin(), gaps.end());
    double mean = 0; for (double g : gaps) mean += g; mean /= gaps.size();
    std::printf("%s: n=%zu 범퍼-정지선 간격 mean %.4f min %.4f p50 %.4f max %.4f m | 다중제동 %d | 정지전 재가속 %d | 미정지 %d\n",
                scen ? "plant=coast_m(0.03) 일치 가정" : "plant=로그 근사(제동 0.9, 중립 0.5)", gaps.size(), mean, gaps.front(), gaps[gaps.size() / 2], gaps.back(), multi, acc, nostop);
    if (scen == 1 && (gaps.front() < .03 || gaps.back() > .07 || multi || nostop || acc)) fail = 1;
    if (scen == 0 && (gaps.front() < .02 || multi || nostop || acc)) fail = 1;
  }
  std::printf(fail ? "FAIL\n" : "PASS\n"); return fail;
}
