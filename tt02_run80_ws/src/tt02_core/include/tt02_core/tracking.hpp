// 기존 FF+FB 경로 추종 법칙 (Run73 tracking.cpp geometric_track + Run60 arc_cmd) 이식.
// 제어 법칙·게인·가변 lookahead 는 변경하지 않음. 생성기·검증기·제어기가 같은 함수를 사용.
#pragma once
#include "tt02_core/common.hpp"
#include "tt02_core/vehicle.hpp"

namespace tt02 {
// Run31 코너 원호 모델 [x, y, heading, radius, direction(+1좌/-1우), angle]
struct ArcModel {
  double x = 0, y = 0, heading = 0, radius = 0; int direction = 0; double angle = kPi / 2;
  bool valid() const { return radius > 0 && (direction == 1 || direction == -1); }
  ArcModel moved(const Pose2& frame) const {  // world -> frame 지역좌표
    Vec2 p = frame.to_local({x, y});
    return {p.x, p.y, wrap(heading - frame.yaw), radius, direction, angle};
  }
  ArcModel to_world(const Pose2& frame) const {
    Vec2 p = frame.to_world({x, y});
    return {p.x, p.y, wrap(heading + frame.yaw), radius, direction, angle};
  }
  Polyline sample(double s0, double s1, double step) const;
};

// Ultra-light station geometry (Run73 r73_reference 와 동일 규약).
struct Reference {
  bool lattice = false;  // time-integrated steering trajectory
  Polyline p; std::vector<double> vx, vy, lens, s, h, mid, k;
  bool build(const Polyline& pts);
  int n() const { return int(p.size()); }
  double end() const { return s.empty() ? 0. : s.back(); }
  double coord(double u, int axis) const;
};

struct TrackCmd { double k = 0, ff = 0, e = 0, herr = 0, lead = 0; int mode = 0; };

// mode: 0 실패(경로 이탈/무효), 1 직선 맞춤, 2 원호, 5 일반 FF+FB
int geometric_track(const Reference& r, double speed, const Pose2& pose, const ArcModel* arc, TrackCmd& out);

// 경로 기준 속도 상한 (reference_path.speed_cap 이식).
double path_speed_cap(const Reference& r, double cmd_k, double cruise, double lat_accel, double decel,
                      double delay, double k_rate = 2.5);

// 실제 제어기 + 조향응답 + 운동학 rollout (경로 지역좌표). 성공 시 poses 채움.
bool rollout(const Reference& r, const ArcModel* arc, Pose2 start, double k0, double speed, double dist,
             const SteerModel& sm, std::vector<Pose2>& poses, double dt = 1. / kSteerRate, double target = kNaN);
}  // namespace tt02
