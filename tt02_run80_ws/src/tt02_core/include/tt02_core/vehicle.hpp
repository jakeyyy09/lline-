// 차량 운동학·조향 응답. Run60 r60_response/step 과 수치 동일 (vehicle_model.hpp 단일 출처).
#pragma once
#include "tt02_core/common.hpp"
#include "tt02_core/vehicle_model.hpp"

namespace tt02 {
constexpr double kSteerRate = 30.0;           // 조향 노드 주기 [Hz] (Run60 응답 모델 기준, 변경 금지)
constexpr double kKMin = -.998, kKMax = 1.009; // 실측 곡률 한계 [1/m]

struct Footprint {
  double front = .31, rear = .08, half = .09;  // 후륜축 기준 [m] (params: front_m, rear_m, half_width)
};

struct SteerModel {
  std::array<double, 7> table = tt02_model::pwm_table();
  double alpha = .5, slew = 2.5;                // steer_filter_alpha, k_rate_max (Run60 고정값)
  double curvature(double us) const { return tt02_model::interp(us, table, tt02_model::curvature); }
  double pwm(double k) const { return std::nearbyint(tt02_model::interp(k, tt02_model::curvature, table)); }
  // r60_response: 1차 필터(30Hz 기준) + 곡률 slew + PWM 반올림. 반환: 적용 곡률, us 출력.
  double response(double k, double cmd, double dt, int* us_out = nullptr) const {
    double old = pwm(k), raw = pwm(cmd);
    double a = 1 - std::pow(1 - alpha, std::max(0., dt) * kSteerRate);
    double f = tt02_model::interp(a * raw + (1 - a) * old, table, tt02_model::curvature);
    if (slew > 0) f = clip(f, k - slew * dt, k + slew * dt);
    double us = pwm(f);
    if (us_out) *us_out = int(us);
    return tt02_model::interp(us, table, tt02_model::curvature);
  }
};

// 후륜축 자전거 모델 1스텝 (run60 step 과 동일 적분).
inline void kinematic_step(Pose2& p, double k, double v, double dt) {
  double ds = v * dt, dh = k * ds;
  p.x += ds * std::cos(p.yaw + dh / 2); p.y += ds * std::sin(p.yaw + dh / 2); p.yaw += dh;
}
}  // namespace tt02
