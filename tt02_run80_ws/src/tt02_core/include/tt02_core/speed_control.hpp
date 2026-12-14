// R4.0e. Shared forward controller at 50 Hz. Odometer is cumulative, in metres.
// DriveCore replaces this instance on explicit START. A blocked drive stays latched
// across mission changes, intermittent path loss and sensor faults.
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>

namespace tt02 {
struct SpeedPI {
  int neutral = 1500, max_us = 1750, brake_us = 1350, reverse_us = 1380;
  double ff_low = 1590, ff25 = 1610, ff30 = 1618, ff50 = 1632;
  double kp = 60, ki = 30, i_limit = 80, hold_tau = .35, filter_tau = .03;
  double start_base = 1595, start_rate = 125, start_max = 1695, start_dist = .009, start_carry = .75, resume_limit = 30;
  double stall_timeout = 1., progress_m = .010, accel = .8;
  double retry_rest = 1., retry_clear_m = .25, fall_rate = 1100;
  double brake_time = .25, brake_min = .05, tap = .12, min_target = .03;
  bool double_tap = true;

  double integ = 0, brake_left = 0, stall_t = 0, v_ref = 0, speed_filtered = 0, over_t = 0;
  double launch_odo = 0, launch_us = 0, progress_odo = 0, ff = 0, demand = 0;
  double rest_left = 0, retry_odo = 0;
  bool retried = false;
  bool running = false, launching = false, fault = false;
  std::optional<double> rev;
  int last_out = 1500;
  const char* mode = "idle";

  bool valid() const {
    for (double x : {kp, ki, i_limit, hold_tau, filter_tau, start_dist, progress_m,
                     retry_rest, retry_clear_m, stall_timeout, fall_rate, accel, brake_time})
      if (!std::isfinite(x)) return false;
    return resume_limit >= 0 && resume_limit <= i_limit && start_carry >= 0 && start_carry <= 1 && neutral == 1500 && max_us <= 1750 && neutral < ff_low && ff_low <= ff25 &&
      ff25 <= ff30 && ff30 <= ff50 && ff50 <= max_us && start_base >= ff_low &&
      start_base <= start_max && start_max <= max_us && start_rate > 0 && start_rate <= 500 &&
      start_dist > 0 && progress_m >= start_dist && stall_timeout > 0 && hold_tau > 0 &&
      retry_rest >= 0 && retry_clear_m >= progress_m && fall_rate > 0 &&
      filter_tau >= 0 && kp >= 0 && ki >= 0 && i_limit >= 0 && accel > 0;
  }
  double feedforward(double v) const {
    if (v <= .25) return ff_low + (ff25 - ff_low) * v / .25;
    if (v <= .30) return ff25 + (ff30 - ff25) * (v - .25) / .05;
    return ff30 + (ff50 - ff30) * (std::min(v, .50) - .30) / .20;
  }
  int out(int us, const char* state) { mode = state; return last_out = us; }

  int update(double target, double measured, double dt, bool brake, double odo) {
    ff = demand = 0;
    if (!std::isfinite(target) || !std::isfinite(measured) || !std::isfinite(dt) ||
        !std::isfinite(odo) || dt < 0 || measured < 0) {
      running = launching = false; over_t = integ = v_ref = brake_left = 0; rev.reset();
      if (rest_left > 0) fault = true;
      rest_left = 0;
      return out(neutral, "invalid");
    }

    // Count time under the preceding drive command, including across brief pauses.
    // An isolated encoder edge cannot restart the protection timer.
    if (retried && odo - retry_odo >= retry_clear_m) retried = false;
    if (odo < progress_odo || odo - progress_odo >= progress_m) {
      progress_odo = odo;
      stall_t = 0;
    } else if (last_out >= ff_low) {
      stall_t += dt;
      if (stall_t >= stall_timeout) {
        // One neutral cooldown per episode. No increase of the next launch cap.
        if (retried || retry_rest == 0 || brake || target < min_target) fault = true;
        else {
          retried = true; retry_odo = odo; rest_left = retry_rest;
          running = launching = false; integ = v_ref = over_t = 0;
          return out(neutral, "rest");
        }
      }
    }
    if (rest_left > 0) {
      if (brake || target < min_target) {
        fault = true; rest_left = 0;
      } else {
        rest_left = std::max(0., rest_left - dt);
        if (rest_left > 1e-9) return out(neutral, "rest");
        rest_left = stall_t = 0; progress_odo = odo;
      }
    }
    if (brake || std::abs(target) < min_target) {
      running = launching = false; over_t = 0; rev.reset();
      v_ref = measured;
      integ = brake ? 0. : integ * std::exp(-dt / hold_tau);
      if (brake && measured > brake_min && brake_left <= 0 && last_out > neutral) brake_left = brake_time;
      if (brake_left > 0) { brake_left -= dt; return out(brake_us, "brake"); }
      return out(neutral, fault ? "blocked" : "idle");
    }
    if (fault) return out(neutral, "blocked");
    brake_left = 0;
    if (target <= -min_target) {
      running = launching = false; over_t = v_ref = integ = 0;
      if (!rev) rev = 0.; else *rev += dt;
      return out(double_tap && *rev >= tap && *rev < 2 * tap ? neutral : reverse_us, "reverse");
    }
    rev.reset();

    if (!running) { speed_filtered = measured; integ = std::min(integ, resume_limit); }
    running = true;
    const double alpha = filter_tau > 0 ? 1 - std::exp(-dt / filter_tau) : 1.;
    speed_filtered += alpha * (measured - speed_filtered);
    over_t = measured > target + .10 ? over_t + dt : 0.;
    if (measured > target + .20 || over_t >= .20) {
      launching = false; integ = std::min(integ, 0.);
      return out(neutral, "coast");
    }

    // Breakaway uses a bounded PWM ramp, independent of the speed error integral.
    if (!launching && measured <= 0) {
      launching = true; launch_odo = odo;
      launch_us = std::clamp(double(last_out), start_base, start_max);
    }
    const double gap = launching ? std::max(0., 1. - measured / target) : 0.;
    // Reduce breakaway effort as soon as edges arrive. Retain a bounded
    // estimate of rolling load only while the speed deficit is substantial.
    const double bias = gap * gap * start_carry * std::max(0., launch_us - ff25);
    if (launching && ((odo - launch_odo >= start_dist && measured >= min_target) ||
                      measured > target + .03)) {
      integ = std::min(i_limit, std::max(std::min(integ, resume_limit), bias));
      launching = false;
      v_ref = measured;
    }

    const int prev = std::max(last_out, neutral);
    const double lo = std::max(double(neutral), prev - std::ceil(fall_rate * dt));
    const double hi = std::min(double(max_us), prev + std::ceil(500 * dt));
    if (launching) {
      // A single edge never clears stall protection.
      v_ref = measured;
      if (measured > 0) {
        demand = std::min(launch_us, std::max(ff25 + bias, feedforward(measured)));
      } else {
        if (prev >= start_base) launch_us = std::min(start_max, launch_us + start_rate * dt);
        demand = launch_us;
      }
      return out(int(std::nearbyint(std::clamp(demand, lo, hi))), "launch");
    }

    v_ref = std::min(target, v_ref + accel * dt);
    ff = feedforward(v_ref);
    const double err = v_ref - speed_filtered;
    // Shed excess rolling-load correction as soon as speed crosses the target.
    // The final slew limit also bounds this reduction.
    if (integ > resume_limit && measured > target)
      integ -= (integ - resume_limit) * alpha;
    const double trim = std::clamp((speed_filtered - target) / .15, 0., 1.);
    const double base = ff - (ff - neutral) * trim + kp * err;
    // Conditional integration includes both PWM saturation and slew limits.
    const double next = std::clamp(integ + ki * err * dt, -i_limit, i_limit);
    if (!((base + next > hi && err > 0) || (base + next < lo && err < 0))) integ = next;
    demand = base + integ;
    return out(int(std::nearbyint(std::clamp(demand, lo, hi))), "track");
  }
};
}  // namespace tt02
