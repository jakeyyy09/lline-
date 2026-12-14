#include "tt02_core/safety.hpp"

namespace tt02 {
namespace {
inline double box_dist(Vec2 p, const Pose2& q, const Footprint& f, double c, double s) {
  double dx = p.x - q.x, dy = p.y - q.y;
  double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  double u=std::max({0.,-f.rear-lx,lx-f.front}), v=std::max(0.,std::abs(ly)-f.half);
  return std::sqrt(u*u+v*v);
}
}  // namespace

double SafetySupervisor::free_distance(const std::vector<Pose2>& poses, const Polyline& pts, const Footprint& f,
                                       double margin, double* min_clear) {
  double clear = kInf, s = 0;
  if (poses.empty()) { if (min_clear) *min_clear = 0; return 0; }
  // 차체 침범(거리 0): 현재·미래 모든 예측 자세에서 무조건 충돌.
  // 여유 안쪽 점: 지금보다 가까워지면 침범 (수치 허용 1 mm, 단 0 미만으로 내려가지 않음). 여유 밖으로 멀어지는 것은 허용
  std::vector<double> need(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    double now = box_dist(pts[i], poses[0], f, std::cos(poses[0].yaw),std::sin(poses[0].yaw));
    if (now <= 0) { if (min_clear) *min_clear = 0; return 0; }
    need[i] = now < margin ? std::max(0., now - 1e-3) : margin;
  }
  // 도달 가능한 점만 (궤적 bounding box + 차체 대각)
  double x0 = kInf, x1 = -kInf, y0 = kInf, y1 = -kInf;
  for (auto& q : poses) { x0 = std::min(x0, q.x); x1 = std::max(x1, q.x); y0 = std::min(y0, q.y); y1 = std::max(y1, q.y); }
  double r = std::hypot(std::max(f.front, f.rear), f.half) + margin + .01;
  std::vector<int> near;
  for (size_t i = 0; i < pts.size(); ++i)
    if (pts[i].x > x0 - r && pts[i].x < x1 + r && pts[i].y > y0 - r && pts[i].y < y1 + r) near.push_back(int(i));
  // 반환 = 침범 직전(마지막 비침범) 예측 자세까지의 주행거리: 이산 rollout 간격(1틱)만큼 보수적. 침범 자세까지 거리로 반환하면 접촉 지점을 지나침
  double s_safe = 0;
  for (size_t j = 0; j < poses.size(); ++j) {
    if (j) s += std::hypot(poses[j].x - poses[j - 1].x, poses[j].y - poses[j - 1].y);
    const double ca=std::cos(poses[j].yaw), sa=std::sin(poses[j].yaw);
    for (int i : near) {
      double d = box_dist(pts[i], poses[j], f, ca,sa);
      clear = std::min(clear, d);
      if (d <= 0 || d < need[i]) { if (min_clear) *min_clear = clear; return s_safe; }
    }
    s_safe = s;
  }
  if (min_clear) *min_clear = clear;
  return kInf;
}

SafetyResult SafetySupervisor::check(const SafetyInput& in) const {
  SafetyResult r;
  const double v_now = std::max(0., in.speed);
  const double stop_dist_now = v_now * cfg.latency + v_now * v_now / (2 * cfg.decel) + cfg.buffer;
  // 1) 센서·자세 유효성 (안전 정지 조건)
  r.pose_age = in.now - in.pose_stamp;
  if (!in.pose_ok || !std::isfinite(r.pose_age) || r.pose_age > cfg.max_pose_age || r.pose_age < -.05) {
    r.reason = "pose_invalid"; r.brake = v_now > .05; return r;
  }
  if (!in.scan || !std::isfinite(in.scan->stamp) || !in.scan->pose_ok) { r.reason = "scan_missing"; r.brake = v_now > .05; return r; }
  r.scan_age = in.now - in.scan->stamp;
  if (r.scan_age > cfg.max_scan_age || r.scan_age < -.10) { r.reason = "scan_expired"; r.brake = v_now > .05; return r; }
  if (!scan_valid(*in.scan)) { r.reason = "scan_invalid"; r.brake = v_now > .05; return r; }
  r.sensors_ok = true;
  if (!std::isfinite(in.planner_stamp) || in.now - in.planner_stamp > cfg.planner_timeout) {
    r.reason = "planner_timeout"; r.brake = v_now > .05; return r;
  }
  auto vmax = [&](double d) {  // v*lat + v^2/2a <= d
    if (d <= 0) return 0.;
    double a = cfg.decel, L = cfg.latency; return -a * L + std::sqrt(a * a * L * L + 2 * a * d);
  };
  auto scan_local = [&] { Polyline pts; pts.reserve(in.scan->pts.size());
    for (auto& p : in.scan->pts) pts.push_back(in.pose.to_local(in.scan->pose.to_world(p)));
    return pts; };
  if (in.open_loop_steer_us) {   // 주차 개루프 단계: 고정 조향 + 진행 방향(전/후진) kinematic rollout
    const double vabs = std::abs(in.v_request), dir = in.v_request < 0 ? -1. : 1.;
    Polyline pts = scan_local(); r.n_points = int(pts.size());
    double v_plan = std::max(.10, std::min(vabs, .8));
    double dist = std::min(cfg.horizon, std::max(v_plan * cfg.latency + v_plan * v_plan / (2 * cfg.decel) + cfg.buffer + .25, .45));
    std::vector<Pose2> poses; Pose2 q{}; double kk = sm.curvature(in.open_loop_steer_us);
    for (double s = 0; s <= dist + 1e-9; s += .02) { poses.push_back(q); kinematic_step(q, kk, dir, .02); }
    r.n_poses = int(poses.size()); r.path_ok = true;
    double clear = kInf; r.s_free = free_distance(poses, pts, fp, cfg.margin, &clear); r.clear = clear;
    r.v_allow = std::min(vabs, vmax(r.s_free - cfg.buffer));
    if (r.s_free < kInf && r.s_free < stop_dist_now) { r.brake = v_now > .05; r.reason = "collision_envelope"; r.v_allow = 0; return r; }
    r.reason = r.s_free < kInf ? "obstacle_limit" : "clear";
    return r;
  }
  // 2) 경로를 현재 자세 지역좌표로 (차량 좌표 rollout)
  Reference ref; ArcModel arc; const ArcModel* arcp = nullptr;
  ref.lattice = in.lattice;
  if (in.arc_world && in.arc_world->valid()) { arc = in.arc_world->moved(in.pose); arcp = &arc; }
  if (!in.path_world || in.path_world->size() < 5) { if (!arcp) { r.reason = "no_path"; return r; } }
  Polyline local = in.path_world ? to_local(in.pose, *in.path_world) : Polyline{};
  if (!arcp && !ref.build(local)) { r.reason = "path_invalid"; return r; }
  if (arcp && local.size() >= 5) ref.build(local);
  double ahead = arcp ? kInf : ref.end() - std::max(0., project(local, {0, 0}).station);
  if (!arcp && ahead < cfg.min_path_ahead) { r.reason = "path_end"; return r; }
  // 3) 최신 스캔을 현재 차량 좌표로 (스캔 시각 자세 -> 현재 자세, 움직임 보상)
  Polyline pts = scan_local();
  r.n_points = int(pts.size());
  // 4) 실제 제어 법칙 rollout: 요청 속도로 (정지거리 + 여유) 만큼
  double v_plan = std::max(.10, std::min(in.v_request, .8));
  double need = v_plan * cfg.latency + v_plan * v_plan / (2 * cfg.decel) + cfg.buffer + .25;
  double dist = std::min(cfg.horizon, std::max(need, .45));
  if (!arcp) dist = std::min(dist, std::max(0., ahead - .10));
  std::vector<Pose2> poses;
  bool ok = rollout(ref, arcp, Pose2{}, in.k, v_plan, dist, sm, poses);
  r.n_poses = int(poses.size());
  if (!ok || poses.size() < 2) { r.reason = "track_fail"; r.brake = false; return r; }
  r.path_ok = true;
  double clear = kInf;
  r.s_free = free_distance(poses, pts, fp, cfg.margin, &clear);
  r.clear = clear;
  // 5) 허용 속도: 충돌 전 정지 가능 + 경로 끝 전 정지 가능
  double room = std::min(r.s_free, arcp ? kInf : ahead) - cfg.buffer;
  r.v_allow = std::min(in.v_request, vmax(room));
  if (r.s_free < kInf && r.s_free < stop_dist_now) { r.brake = v_now > .05; r.reason = "collision_envelope"; r.v_allow = 0; return r; }
  r.reason = r.s_free < kInf ? "obstacle_limit" : "clear";
  return r;
}
}  // namespace tt02
