// R4.0e synthetic plant with quantized encoder.
// 모델 [가정]: LongPlant 1차 응답 + 정지마찰(정지 중 출력 < u_break 이면 움직이지 않음) + 부하(u0 상승) + 구동 하한 아래 감속 1.3 m/s^2
//   (실측 근거: 급조향 중 출력 1583~1591 에서 0.29 -> 0 m/s 0.2~0.26 s, 정지 후 1631~1636 us 에서 재출발 실패 - 022139·030443)
// 엔코더 [가정]: 286.75 counts/m, 0.12 s 창, 0.3 s 무펄스 -> 0 (hw_driver_node 와 같은 방식)
#include <cmath>
#include <cstdio>
#include <deque>
#include <string>
#include "tt02_core/mission.hpp"
#include "tt02_core/speed_control.hpp"
#include "tt02_core/speed_planner.hpp"
using namespace tt02;

static int fails = 0;
static void check(const std::string& name, bool ok, const std::string& info) {
  std::printf("%-44s %s %s\n", name.c_str(), ok ? "PASS" : "FAIL", info.c_str()); if (!ok) ++fails;
}
struct StickPlant {
  double tau = .49, kg = .00682, u0 = 1578, u_break = 1640, drag = 1.3, v = 0, odo = 0;
  void step(int us, double dt) {
    if (v <= 0 && us < u_break) { v = 0; return; }
    double a = us >= u0 ? (kg * (us - u0) - v) / tau : (us < 1400 ? -.9 : -drag);
    double nv = std::max(0., v + a * dt); if (nv < .01 && us < u_break) nv = 0;
    odo += .5 * (v + nv) * dt; v = nv;
  }
};
struct Encoder {
  double cpm = 286.75, win = .12, zero_after = .3, last_edge = -1e9; std::deque<std::pair<double, long>> h; long last_c = 0;
  double read(double t, double odo) {
    long c = long(std::floor(odo * cpm)); if (c != last_c) { last_edge = t; last_c = c; }
    h.push_back({t, c}); while (h.size() > 2 && t - h.front().first > win) h.pop_front();
    double dt = t - h.front().first, v = dt > 1e-3 ? (c - h.front().second) / dt / cpm : 0.;
    return t - last_edge > zero_after ? 0. : v;
  }
};

int main() {
  const double dt = .02;
  for (double ub : {1605., 1630., 1640., 1650., 1690., 1700.}) {
    SpeedPI pi; StickPlant car; car.u0 = 1600; car.u_break = ub; Encoder enc;
    double first = -1, peak = 0; int mx = 0;
    for (int i = 0; i < 500; ++i) {
      const double v = enc.read(i*dt, car.odo);
      int us = pi.update(.20, v, dt, false, enc.last_c / enc.cpm);
      mx = std::max(mx, us);
      car.step(us, dt);
      if (first < 0 && enc.last_c >= 3) first = i*dt;
      peak = std::max(peak, car.v);
    }
    char b[160]; std::snprintf(b,sizeof b,"break=%.0f t=%.2f max_us=%d peak=%.3f dist=%.3f",ub,first,mx,peak,car.odo);
    check("breakaway",mx <= pi.start_max && (ub > pi.start_max ?
      pi.fault && car.odo == 0 && pi.last_out == pi.neutral :
      first > 0 && first <= 1.2 && !pi.fault && car.odo > .5 && peak < .26),b);
  }
  for (double target : {.12,.18,.25,.30,.50}) {
    SpeedPI pi; int pulses = 0, active = 0; bool safe = true;
    for (int i=0; i<400; ++i) {
      if (i == 22 || i == 41) ++pulses;
      const int us = pi.update(i>=100 && i<200 ? 0 : target,
          (i>=22 && i<28) || (i>=41 && i<47) ? .035 : 0, dt,false,pulses/286.75);
      if (us >= pi.ff_low) ++active;
      if (i>=62 && us != pi.neutral) safe = false;
    }
    check("two_edges_and_interrupted_permission",safe && pi.fault && active <= 51 && active >= 45,std::to_string(target));
  }
  {
    SpeedPI pi; pi.integ = 30;
    for (int i=0;i<10;++i) pi.update(0,0,dt,false,0);
    check("short_hold_decay",pi.integ>15 && pi.integ<18 && pi.last_out==1500,"");
    for (int i=0;i<20;++i) pi.update(.30,0,dt,false,0);
    check("brake_during_launch",pi.update(.30,.1,dt,true,.004)==1350 && pi.integ==0 && !pi.launching,"");
    check("invalid_sensor",pi.update(.30,NAN,dt,false,0)==1500 && pi.update(.30,0,dt,false,NAN)==1500,"");
    pi.max_us = 1751;
    check("reject_invalid_ceiling",!pi.valid(),"");
  }
  {
    SpeedPI pi; pi.v_ref=.5;
    pi.update(.5,.1,dt,false,0);
    check("slew_anti_windup",pi.integ==0 && pi.last_out==1510,"");
    pi.last_out=1750; pi.i_limit=200; pi.integ=150;
    check("saturation_anti_windup",pi.update(.5,.1,dt,false,.02)==1750 && pi.integ==150,"");
  }
  {
    SpeedPI pi; StickPlant car; Encoder enc;
    double peak=0;
    for (int i=0;i<400;++i) {
      car.u0 = i>=100 && i<200 ? 1630 : 1578;
      car.u_break = 1650;
      double v=enc.read(dt*i,car.odo);
      int us=pi.update(.3,v,dt,false,enc.last_c/enc.cpm);
      car.step(us,dt);
      if(i>=200) peak=std::max(peak,car.v);
    }
    check("load_release",!pi.fault && peak<.4 && std::abs(car.v-.30)<.04,std::to_string(peak));
  }
  {
    SpeedPI pi;
    SpeedPlanner sp; MissionConfig mc; sp.creep = mc.v_creep; sp.coast = mc.stop_coast_m; sp.decel = mc.stop_profile_decel;
    StickPlant car; car.u0 = 1600; car.u_break = 1640; Encoder enc;
    // 정지 목표 1.0 m 앞, 0.25 m/s 정상 주행에서 시작 (부하 정상 상태 출력 ~1637)
    car.v = .25; for (int i = 0; i < 100; ++i) { double t = i * dt; double v = enc.read(t, car.odo); pi.update(.25, v, dt, false, enc.last_c / enc.cpm); car.step(pi.last_out, dt); }
    const double t0 = 100 * dt, stop_odo = car.odo + 1.0; double t_stop = -1; int mx = 0;
    for (int i = 0; i * dt < 25; ++i) {
      double t = t0 + i * dt; MissionPlan p; p.v_cap = .25; p.stop.active = true; p.stop.stop_odo = stop_odo; p.stop.approach_cap = .25; p.stop.source = "test";
      auto o = sp.update(p, car.odo, 9, 9, false);
      double v = enc.read(t, car.odo); int us = pi.update(o.target, v, dt, o.brake, enc.last_c / enc.cpm); car.step(us, dt); mx = std::max(mx, us);
      if (o.source == std::string("stop_reached") && car.v == 0 && t_stop < 0) t_stop = t - t0;
    }
    const double err = car.odo - stop_odo;
    check("stop_from_cruise",t_stop>=0 && !pi.fault && err<=mc.stop_coast_m+1e-6 && err>=-.05 && mx<=1750,std::to_string(err));
  }
  {
    SpeedPI pi;
    SpeedPlanner sp; MissionConfig mc; sp.creep = mc.v_creep; sp.coast = mc.stop_coast_m; sp.decel = mc.stop_profile_decel;
    StickPlant car; car.u0 = 1600; car.u_break = 1640; Encoder enc; const double stop_odo = .09; double t_stop = -1; int mx = 0;
    for (int i = 0; i * dt < 20; ++i) {
      double t = i * dt; MissionPlan p; p.v_cap = .25; p.stop.active = true; p.stop.stop_odo = stop_odo; p.stop.approach_cap = .25; p.stop.source = "test";
      auto o = sp.update(p, car.odo, 9, 9, false);
      double v = enc.read(t, car.odo); int us = pi.update(o.target, v, dt, o.brake, enc.last_c / enc.cpm); car.step(us, dt); mx = std::max(mx, us);
      if (o.source == std::string("stop_reached") && car.v == 0 && t_stop < 0) t_stop = t;
    }
    const double err = car.odo - stop_odo;
    check("restart_near_stop_022139",t_stop>=0 && !pi.fault && err<=mc.stop_coast_m+1e-6 && err>=-.05 && mx<=1750,std::to_string(err));
  }
  // Quantized encoder: high static friction followed immediately by low drag.
  for (double target : {.12, .18, .25, .30}) {
    SpeedPI pi; StickPlant car; Encoder enc; car.u_break = 1690;
    double peak = 0; bool slew_ok = true;
    for (int i = 0; i < 250; ++i) {
      const double v = enc.read(i * dt, car.odo);
      const int prev = pi.last_out;
      const int us = pi.update(target, v, dt, false, enc.last_c / enc.cpm);
      if (us > pi.neutral && (us - prev > 10 || prev - us > pi.fall_rate * dt)) slew_ok = false;
      car.step(us, dt);
      peak = std::max(peak, car.v);
    }
    check("breakaway_low_drag", slew_ok && !pi.fault && car.odo > .3 && peak <= target + .05,
          "target=" + std::to_string(target) + " peak=" + std::to_string(peak));
  }
  // No path for ten ticks. No outward PWM during hold, then resume under load.
  {
    SpeedPI pi; StickPlant car; Encoder enc; car.u_break = 1640; car.u0 = 1600;
    bool neutral = true; double before = 0, held = 0, at_hold = 0, peak = 0;
    for (int i = 0; i < 600; ++i) {
      const double v = enc.read(i * dt, car.odo);
      const bool lost = i >= 300 && i < 310;
      if (i == 300) { before = pi.integ; at_hold = car.odo; }
      if (i == 310) held = pi.integ;
      const int us = pi.update(lost ? 0 : .30, v, dt, false, enc.last_c / enc.cpm);
      if (lost && us != pi.neutral) neutral = false;
      car.step(us, dt);
      if (i >= 310) peak = std::max(peak,car.v);
    }
    check("short_path_loss",neutral && before > 0 && held > 0 && held < before &&
          !pi.fault && car.odo - at_hold > .5 && peak <= .35, std::to_string(peak));
  }
  // Keep locked throughout, or release during cooldown and request an immediate safety stop.
  for (bool release : {false, true}) {
    SpeedPI pi; StickPlant car; Encoder enc;
    bool stop = false, stopped = false, safe = true;
    int attempts = 0, active = 0, longest = 0;
    for (int i = 0; i < 350; ++i) {
      car.u_break = release && i >= 85 ? 1630 : 2000;
      const double v = enc.read(i * dt, car.odo);
      if (release && enc.last_c >= 3) stop = true;
      const int prev = pi.last_out;
      const int us = pi.update(stop ? 0 : .30, v, dt, stop, enc.last_c / enc.cpm);
      if (us > pi.neutral && prev <= pi.neutral) ++attempts;
      active = us >= pi.ff_low && car.v == 0 ? active + 1 : 0;
      longest = std::max(longest, active);
      if (stop && us > pi.neutral) safe = false;
      car.step(us, dt);
      if (stop && car.v == 0) stopped = true;
    }
    check(release ? "safety_stop_after_retry" : "locked_two_attempts",
          attempts == 2 && safe && longest <= 51 && pi.last_out == pi.neutral &&
          (release ? stopped && !pi.fault : pi.fault && car.odo == 0), std::to_string(attempts));
  }
  for (int event = 0; event < 3; ++event) {
    SpeedPI pi; bool safe = true;
    for (int i = 0; i < 300; ++i) {
      const int us = pi.update(i == 75 && event == 0 ? 0 : .25,
                              i == 75 && event == 1 ? NAN : 0, dt, i == 75 && event == 2, 0);
      if (i >= 75 && us > pi.neutral) safe = false;
    }
    check("cancel_retry_on_stop_invalid_or_brake", safe && pi.fault, std::to_string(event));
  }
  // Different breakaway and running loads. Release the sustained load at 12 s.
  for (double resistance : {1578., 1600., 1610., 1620., 1630., 1640.}) {
    for (double threshold : {1650., 1690.}) {
      SpeedPI pi; StickPlant car; Encoder enc;
      car.u0 = resistance; car.u_break = threshold;
      double peak = 0, steady = 0, recovered = 0;
      for (int i = 0; i < 900; ++i) {
        if (i == 600) car.u0 = 1578;
        const double v = enc.read(i * dt, car.odo);
        int us = pi.update(.30, v, dt, false, enc.last_c / enc.cpm);
        car.step(us, dt);
        peak = std::max(peak, car.v);
        if (i >= 500 && i < 600) steady += car.v / 100.;
        if (i >= 800) recovered += car.v / 100.;
      }
      char b[160];
      std::snprintf(b, sizeof b, "u0=%.0f break=%.0f steady=%.3f peak=%.3f recovered=%.3f",
                    resistance, threshold, steady, peak, recovered);
      check("sustained_load_release", !pi.fault && std::abs(steady - .30) <= .04 &&
            peak < .40 && std::abs(recovered - .30) < .04, b);
    }
  }
  return fails ? 1 : 0;
}
