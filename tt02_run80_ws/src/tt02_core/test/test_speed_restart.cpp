// (R4.0c) SpeedPI 정지 보호 후 제한 재출발 시험 (합성, 실차 아님).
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
// 공통 기록: 최대 출력, 정지 중 출력 > 1610 연속 최장 시간, 재시도 횟수, 최종 래치 여부
struct Log { int max_us = 1500; double worst_lock = 0, lock = 0; int max_retries = 0; };
static void note(Log& L, const SpeedPI& pi, int us, double v, double dt) {
  L.max_us = std::max(L.max_us, us); L.max_retries = std::max(L.max_retries, pi.retries);
  L.lock = (v <= 0 && us > pi.ff_offset + pi.stall_margin) ? L.lock + dt : 0.; L.worst_lock = std::max(L.worst_lock, L.lock);
}
// 정지 상태(부하·정지마찰)에서 일정 목표 -> 재출발 여부
static double restart_run(SpeedPI pi, double target, double u0, double u_break, double T, Log& L, bool* latched) {
  StickPlant car; car.u0 = u0; car.u_break = u_break; Encoder enc; const double dt = .02;
  for (int i = 0; i * dt < T; ++i) { double t = i * dt; double m = enc.read(t, car.odo); int us = pi.update(target, m, dt, false); car.step(us, dt); note(L, pi, us, car.v, dt); }
  if (latched) *latched = pi.fault; return car.odo;
}
int main() {
  const double dt = .02;
  // 1) 급조향 부하 정지 후 재출발: u_break 1640 [가정] (022139·030443 정지 후 1631~1636 에서 실패)
  // 3회 재시도 도달 범위 [가정] 1630~1650 은 재출발, 1700(도달 불가)은 래치·구속 시간 제한 확인
  for (double ub : {1630., 1640., 1650., 1700.}) {
    SpeedPI legacy; legacy.stall_retries = 0;   // R4.0a 동작 (재시도 없음 + fault 시 적분 0) 과 같은 재출발 결과
    Log La, Lb; bool la = false, lb = false;
    double da = restart_run(legacy, .20, 1600, ub, 12, La, &la), db = restart_run(SpeedPI{}, .20, 1600, ub, 12, Lb, &lb);
    char b[200]; std::snprintf(b, sizeof b, "u_break=%.0f | 재시도0: 이동 %.2f m latched=%d max_us=%d | R4.0c: 이동 %.2f m latched=%d retries=%d max_us=%d lock_max=%.2f s",
                               ub, da, la, La.max_us, db, lb, Lb.max_retries, Lb.max_us, Lb.worst_lock);
    // 기준: 2회 재시도 안에 도달 가능한 정지마찰이면 재출발, 출력 <= max_us, 연속 구속 출력 <= stall_timeout + 1 주기
    const bool reach = ub <= 1650;   // 1700: 재출발 기대 없음 (래치 확인은 아래 locked_wheel)
    check("restart_after_stall_ub" + std::to_string(int(ub)), (reach ? (db > .5 && !lb) : (db == 0 && lb && Lb.max_retries == SpeedPI{}.stall_retries)) && Lb.max_us <= SpeedPI{}.max_us && Lb.worst_lock <= SpeedPI{}.stall_timeout + dt + 1e-9, b);
  }
  // 2) 물리적 구속 (움직이지 않음): 재시도 2회 후 래치, 래치 후 중립 유지, 목표 0 1 s 후 해제
  {
    SpeedPI pi; Log L; bool latched = false;
    restart_run(pi, .25, 1600, 1e9, 0, L, nullptr);
    StickPlant car; car.u_break = 1e9; Encoder enc; int after_latch_max = 1500; double latch_t = -1;
    for (int i = 0; i * dt < 20; ++i) { double t = i * dt; int us = pi.update(.25, enc.read(t, car.odo), dt, false); car.step(us, dt); note(L, pi, us, car.v, dt);
      if (pi.fault && pi.retries >= pi.stall_retries && latch_t < 0) latch_t = t; if (latch_t >= 0) after_latch_max = std::max(after_latch_max, us); }
    latched = pi.fault;
    for (int i = 0; i < 60; ++i) pi.update(0, 0, dt, false);   // 목표 0 1.2 s
    char b[200]; std::snprintf(b, sizeof b, "retries=%d latched=%d latch_t=%.1f s 래치 후 최대 %d us lock_max=%.2f s max_us=%d | 목표0 1.2s 후 fault=%d retries=%d",
                               L.max_retries, latched, latch_t, after_latch_max, L.worst_lock, L.max_us, pi.fault, pi.retries);
    check("locked_wheel_latches_after_retries", L.max_retries == SpeedPI{}.stall_retries && latched && after_latch_max == 1500 &&
          L.worst_lock <= SpeedPI{}.stall_timeout + dt + 1e-9 && !pi.fault && pi.retries == 0, b);
  }
  // 3) fault 중 제동 신호 또는 정지 목표: 재시도하지 않음 (안전 정지·정상 정지 우선)
  {
    SpeedPI pi; pi.fault = true; int mx = 1500;
    for (int i = 0; i < 250; ++i) mx = std::max(mx, pi.update(.25, 0, dt, true));   // 제동 5 s
    const bool brake_ok = pi.fault && mx == 1500 && pi.retries == 0;
    for (int i = 0; i < 30; ++i) pi.update(.25, 0, dt, false);                     // 허가 0.6 s (< 휴지 1 s)
    pi.update(.25, 0, dt, true);                                                    // 다시 제동 -> 휴지 초기화
    for (int i = 0; i < 30; ++i) pi.update(.25, 0, dt, false);
    const bool rest_reset = pi.fault && pi.retries == 0;
    for (int i = 0; i < 30; ++i) pi.update(.25, NAN, dt, false);                    // 센서 무효 -> 중립, 진행 없음
    const bool sensor_ok = pi.fault && pi.retries == 0;
    char b[160]; std::snprintf(b, sizeof b, "제동 중 fault 유지·중립=%d 휴지 중 제동 시 초기화=%d 센서 무효 시 재시도 없음=%d", brake_ok, rest_reset, sensor_ok);
    check("no_retry_under_brake_or_invalid_sensor", brake_ok && rest_reset && sensor_ok, b);
  }
  // 4) 정지 목표 접근 중 저속 정지 (022139 유형, 부하 u0 1600, 정지마찰 1640): 정지 프로파일 그대로 정지 목표 이내 정지
  for (int legacy = 1; legacy >= 0; --legacy) {
    SpeedPI pi; if (legacy) pi.stall_retries = 0;
    SpeedPlanner sp; MissionConfig mc; sp.creep = mc.v_creep; sp.coast = mc.stop_coast_m; sp.decel = mc.stop_profile_decel;
    StickPlant car; car.u0 = 1600; car.u_break = 1640; Encoder enc;
    // 정지 목표 1.0 m 앞, 0.25 m/s 정상 주행에서 시작 (부하 정상 상태 출력 ~1637)
    car.v = .25; for (int i = 0; i < 100; ++i) { double t = i * dt; pi.update(.25, enc.read(t, car.odo), dt, false); car.step(pi.last_out, dt); }
    const double t0 = 100 * dt, stop_odo = car.odo + 1.0; double t_stop = -1; Log L;
    for (int i = 0; i * dt < 25; ++i) {
      double t = t0 + i * dt; MissionPlan p; p.v_cap = .25; p.stop.active = true; p.stop.stop_odo = stop_odo; p.stop.approach_cap = .25; p.stop.source = "test";
      auto o = sp.update(p, car.odo, 9, 9, false);
      int us = pi.update(o.target, enc.read(t, car.odo), dt, o.brake); car.step(us, dt); note(L, pi, us, car.v, dt);
      if (o.source == std::string("stop_reached") && car.v == 0 && t_stop < 0) t_stop = t - t0;
    }
    const double err = car.odo - stop_odo;
    char b[200]; std::snprintf(b, sizeof b, "%s: 정지목표 대비 %+.3f m stop_reached=%.1f s latched=%d retries=%d max_us=%d lock_max=%.2f s",
                               legacy ? "재시도0" : "R4.0c", err, t_stop, pi.fault, L.max_retries, L.max_us, L.worst_lock);
    // 기준(R4.0c): 정지 목표 도달(래치 없음), 정지 목표 + coast 0.03 m 이내 (정지 프로파일·인정 범위 변경 없음)
    if (!legacy) check("stop_target_after_low_speed_stall", t_stop >= 0 && !pi.fault && err <= mc.stop_coast_m + 1e-6 && err >= -.05, b);
    else std::printf("%-44s INFO %s\n", "stop_target_after_low_speed_stall_legacy", b);
  }
  // 5) 정지 목표 0.09 m 앞 정지 상태 (022139: rem 0.089 에서 고착): 재출발 후 정지 목표 + coast 이내 정지, 래치 없음
  for (int legacy = 1; legacy >= 0; --legacy) {
    SpeedPI pi; if (legacy) pi.stall_retries = 0;
    SpeedPlanner sp; MissionConfig mc; sp.creep = mc.v_creep; sp.coast = mc.stop_coast_m; sp.decel = mc.stop_profile_decel;
    StickPlant car; car.u0 = 1600; car.u_break = 1640; Encoder enc; const double stop_odo = .09; double t_stop = -1; Log L;
    for (int i = 0; i * dt < 20; ++i) {
      double t = i * dt; MissionPlan p; p.v_cap = .25; p.stop.active = true; p.stop.stop_odo = stop_odo; p.stop.approach_cap = .25; p.stop.source = "test";
      auto o = sp.update(p, car.odo, 9, 9, false);
      int us = pi.update(o.target, enc.read(t, car.odo), dt, o.brake); car.step(us, dt); note(L, pi, us, car.v, dt);
      if (o.source == std::string("stop_reached") && car.v == 0 && t_stop < 0) t_stop = t;
    }
    const double err = car.odo - stop_odo;
    char b[200]; std::snprintf(b, sizeof b, "%s: 정지목표 대비 %+.3f m stop_reached=%.1f s latched=%d retries=%d max_us=%d lock_max=%.2f s",
                               legacy ? "재시도0" : "R4.0c", err, t_stop, pi.fault, L.max_retries, L.max_us, L.worst_lock);
    if (!legacy) check("restart_near_stop_target_022139_type", t_stop >= 0 && !pi.fault && err <= mc.stop_coast_m + 1e-6 && L.worst_lock <= pi.stall_timeout + dt + 1e-9, b);
    else std::printf("%-44s INFO %s\n", "restart_near_stop_target_legacy", b);
  }
  std::printf("TOTAL FAIL = %d\n", fails);
  return fails ? 1 : 0;
}
