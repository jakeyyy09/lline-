// 합성 시뮬레이션용 종방향/횡방향 차량 모델 (테스트 전용, 실차 아님).
// 종방향: Run78A run.csv (20 Hz) 기록에서 근사한 1차 모델 [가정]
//   u>1505: dv/dt = (kg*(u-u0) - v)/tau, tau 0.49 s, kg 0.00682 (m/s)/us, u0 1578 us
//   중립(1500): -0.5 m/s^2, 제동(<1400): -0.9 m/s^2
// 횡방향: SteerModel 응답 + kinematic_step (Run60 동일)
#pragma once
#include <random>
#include "tt02_core/vehicle.hpp"

namespace tt02 {
struct LongPlant {
  double tau = .49, kg = .00682, u0 = 1578, coast = .5, brake = .9, v = 0, odo = 0;
  void step(int us, double dt) {
    double a;
    if (us >= 1505) a = (std::max(0., kg * (us - u0)) - v) / tau;
    else if (us < 1400) a = -brake;
    else a = -coast;
    double nv = v + a * dt; if (nv < 0) nv = 0;
    odo += .5 * (v + nv) * dt; v = nv;
  }
};
}  // namespace tt02
