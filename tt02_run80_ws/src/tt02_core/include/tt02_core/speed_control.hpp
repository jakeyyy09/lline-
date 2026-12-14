// 속도 PI (Run61 control61.hpp Speed 원문 이식). 게인·보호 로직 동일.
// Run80 변경점 없음: 제동 펄스 발생 원인(계획-스캔 결합 인가)은 상위 SafetySupervisor 구조로 제거.
// (R4.0c) 정지 보호(stall fault) 후 제한 재출발만 추가. 게인·FF·제동·후진·가속 제한·출력 변화율 제한은 그대로.
//   - 대상: 목표 >= min_target 이고 제동 없음이 휴지(stall_rest) 내내 유지된 경우 = 상위 속도 계획(경로·미션·SafetySupervisor 허용속도
//     최솟값)이 주행을 허가한 의도하지 않은 정지. 정상 정지·안전 정지(목표 < min_target 또는 제동)·센서 이상(입력 무효)은 기존 처리
//   - 적분: fault 시 0 으로 지우지 않고 [0, i_limit] 유지 -> 재시도마다 출력이 이어서 증가 (상한 = 기존 i_limit·max_us)
//   - 재시도 stall_retries 회 후에도 무이동이면 기존과 같이 래치 (해제 = 목표 < min_target 1 s, 물리적 구속 의심 시 보호)
//   - 재시도 횟수 초기화: 목표 < min_target (정상 정지) 또는 1 s 이상 이동 확인. 제동 신호만으로는 초기화 안 함
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>

namespace tt02 {
struct SpeedPI {
  int neutral = 1500, ff_offset = 1590, max_us = 1750, brake_us = 1350, reverse_us = 1380;
  double ff_gain = 60, kp = 40, ki = 60, i_limit = 80, brake_time = .25, brake_min = .05, tap = .12, stall_timeout = 1,
         stall_margin = 20, min_target = .03, accel = .8;
  double stall_rest = 1.; int stall_retries = 3;   // (R4.0c) [가정] 정지 보호 후 휴지 [s], 자동 재시도 횟수 (재시도당 출력 약 +8~15 us, 실차 확인 필요)
  bool double_tap = true;
  double integ = 0, brake_left = 0, stall_t = 0, fault_clear_t = 0, v_ref = 0, speed_filtered = 0, over_t = 0, rest_t = 0, moving_t = 0;
  int retries = 0;
  bool speed_initialized = false, fault = false; std::optional<double> rev; int last_out = 1500;
  int out(int x) { return last_out = x; }
  void reset() { speed_initialized = false; over_t = 0; integ = 0; v_ref = 0; rev.reset(); brake_left = 0; stall_t = 0; last_out = neutral; }
  int update(double target, double measured, double dt, bool brake) {
    auto ok = [](double v) { return std::isfinite(v); };
    if (!ok(target) || !ok(measured) || !ok(dt) || dt < 0 || measured < 0) { speed_initialized = false; over_t = 0; integ = 0; v_ref = 0; rev.reset(); brake_left = 0; stall_t = 0; rest_t = 0; return out(neutral); }
    if (fault) {
      speed_initialized = false; over_t = 0;
      if (std::abs(target) < min_target) { rest_t = 0; fault_clear_t += dt; if (fault_clear_t >= 1.) { fault = false; retries = 0; integ = 0; } }
      else {
        fault_clear_t = 0;
        // (R4.0c) 주행 허가(목표 >= min_target, 제동 없음) 연속 유지 + 재시도 잔여 -> 휴지 후 재시도. 아니면 휴지 시간 초기화
        if (target >= min_target && !brake && retries < stall_retries) { rest_t += dt; if (rest_t >= stall_rest) { fault = false; ++retries; rest_t = 0; stall_t = 0; } }
        else rest_t = 0;
      }
      return out(neutral);
    }
    if (target <= -min_target) { speed_initialized = false; over_t = 0; v_ref = 0; integ = 0; stall_t = 0; if (!rev) rev = 0.; else *rev += dt; if (double_tap && *rev < 2 * tap) return out(*rev < tap ? reverse_us : neutral); return out(reverse_us); }
    rev.reset();
    if (brake || target < min_target) { speed_initialized = false; over_t = 0; v_ref = measured; integ = 0; stall_t = 0; moving_t = 0; if (target < min_target) retries = 0; if (brake && measured > brake_min && brake_left <= 0 && last_out > neutral) brake_left = brake_time; if (brake_left > 0) { brake_left -= dt; return out(brake_us); } return out(neutral); }
    brake_left = 0;
    double requested = target;
    if (accel > 0 && target > v_ref) v_ref = std::min(target, v_ref + accel * dt); else v_ref = target;
    target = v_ref;
    if (!speed_initialized) { speed_filtered = measured; speed_initialized = true; }
    speed_filtered += (1 - std::exp(-std::min(dt, .10) / .08)) * (measured - speed_filtered);
    over_t = measured > requested + .10 ? over_t + dt : 0.;
    if (measured > requested + .20 || over_t >= .20) { integ = std::min(integ, 0.); stall_t = 0; return out(neutral); }
    if (measured > 0) { moving_t += dt; if (moving_t >= 1.) retries = 0; } else moving_t = 0;   // (R4.0c) 1 s 이동 확인 시 재시도 횟수 초기화
    double err = target - speed_filtered, ff = ff_offset + ff_gain * target;
    double excess = std::max(0., speed_filtered - requested);
    double gain = std::clamp(1. - excess / .15, 0., 1.);
    ff = neutral + (ff - neutral) * gain;
    double u = ff + kp * err + integ;
    if ((neutral <= u && u <= max_us) || (u > max_us && err < 0) || (u < neutral && err > 0)) integ = std::clamp(integ + ki * err * dt, -i_limit, i_limit);
    int us = int(std::nearbyint(std::clamp(ff + kp * err + integ, double(neutral), double(max_us))));
    if (us > ff_offset + stall_margin && measured <= 0) { stall_t += dt; if (stall_t >= stall_timeout) { fault = true; fault_clear_t = 0; rest_t = 0; integ = std::clamp(integ, 0., i_limit); return out(neutral); } } else stall_t = 0;
    if (last_out >= neutral) us = std::clamp(us, std::max(neutral, last_out - int(std::ceil(650 * dt))), std::min(max_us, last_out + int(std::ceil(500 * dt))));
    return out(us);
  }
};
}  // namespace tt02
