// 속도 PI (Run61 control61.hpp Speed 원문 이식). 게인·보호 로직 동일.
// Run80 변경점 없음: 제동 펄스 발생 원인(계획-스캔 결합 인가)은 상위 SafetySupervisor 구조로 제거.
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>

namespace tt02 {
struct SpeedPI {
  int neutral = 1500, ff_offset = 1590, max_us = 1750, brake_us = 1350, reverse_us = 1380;
  double ff_gain = 60, kp = 40, ki = 60, i_limit = 80, brake_time = .25, brake_min = .05, tap = .12, stall_timeout = 1,
         stall_margin = 20, min_target = .03, accel = .8;
  bool double_tap = true;
  double integ = 0, brake_left = 0, stall_t = 0, fault_clear_t = 0, v_ref = 0, speed_filtered = 0, over_t = 0;
  bool speed_initialized = false, fault = false; std::optional<double> rev; int last_out = 1500;
  int out(int x) { return last_out = x; }
  void reset() { speed_initialized = false; over_t = 0; integ = 0; v_ref = 0; rev.reset(); brake_left = 0; stall_t = 0; last_out = neutral; }
  int update(double target, double measured, double dt, bool brake) {
    auto ok = [](double v) { return std::isfinite(v); };
    if (!ok(target) || !ok(measured) || !ok(dt) || dt < 0 || measured < 0) { speed_initialized = false; over_t = 0; integ = 0; v_ref = 0; rev.reset(); brake_left = 0; stall_t = 0; return out(neutral); }
    if (fault) { speed_initialized = false; over_t = 0; if (std::abs(target) < min_target) { fault_clear_t += dt; if (fault_clear_t >= 1.) fault = false; } else fault_clear_t = 0; return out(neutral); }
    if (target <= -min_target) { speed_initialized = false; over_t = 0; v_ref = 0; integ = 0; stall_t = 0; if (!rev) rev = 0.; else *rev += dt; if (double_tap && *rev < 2 * tap) return out(*rev < tap ? reverse_us : neutral); return out(reverse_us); }
    rev.reset();
    if (brake || target < min_target) { speed_initialized = false; over_t = 0; v_ref = measured; integ = 0; stall_t = 0; if (brake && measured > brake_min && brake_left <= 0 && last_out > neutral) brake_left = brake_time; if (brake_left > 0) { brake_left -= dt; return out(brake_us); } return out(neutral); }
    brake_left = 0;
    double requested = target;
    if (accel > 0 && target > v_ref) v_ref = std::min(target, v_ref + accel * dt); else v_ref = target;
    target = v_ref;
    if (!speed_initialized) { speed_filtered = measured; speed_initialized = true; }
    speed_filtered += (1 - std::exp(-std::min(dt, .10) / .08)) * (measured - speed_filtered);
    over_t = measured > requested + .10 ? over_t + dt : 0.;
    if (measured > requested + .20 || over_t >= .20) { integ = std::min(integ, 0.); stall_t = 0; return out(neutral); }
    double err = target - speed_filtered, ff = ff_offset + ff_gain * target;
    double excess = std::max(0., speed_filtered - requested);
    double gain = std::clamp(1. - excess / .15, 0., 1.);
    ff = neutral + (ff - neutral) * gain;
    double u = ff + kp * err + integ;
    if ((neutral <= u && u <= max_us) || (u > max_us && err < 0) || (u < neutral && err > 0)) integ = std::clamp(integ + ki * err * dt, -i_limit, i_limit);
    int us = int(std::nearbyint(std::clamp(ff + kp * err + integ, double(neutral), double(max_us))));
    if (us > ff_offset + stall_margin && measured <= 0) { stall_t += dt; if (stall_t >= stall_timeout) { fault = true; fault_clear_t = 0; integ = 0; return out(neutral); } } else stall_t = 0;
    if (last_out >= neutral) us = std::clamp(us, std::max(neutral, last_out - int(std::ceil(650 * dt))), std::min(max_us, last_out + int(std::ceil(500 * dt))));
    return out(us);
  }
};
}  // namespace tt02
