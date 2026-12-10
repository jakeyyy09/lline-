// Run80 DriveCore: ROS 비의존 주행 핵심. ROS 노드(tt02_drive)와 폐루프 시뮬레이터가 같은 코드를 사용한다.
// 스레드 모델(노드에서): 입력 콜백 -> on_*() (짧은 잠금, 복사만)
//   plan_tick  20 Hz : 미션 + 경로 생성 + PathArbiter  (무거운 계산, 입력 스냅샷으로 잠금 밖에서)
//   steer_tick 30 Hz : 현재 자세로 확정 경로 재추종 (geometric_track, 계획 시점 k 사용 안 함)
//   control_tick 50 Hz : SafetySupervisor + 속도 계획 + 속도 PI  (계획 지연과 무관)
#pragma once
#include <mutex>
#include <optional>
#include "tt02_core/avoid.hpp"
#include "tt02_core/corner.hpp"
#include "tt02_core/mission.hpp"
#include "tt02_core/pose_history.hpp"
#include "tt02_core/safety.hpp"
#include "tt02_core/speed_control.hpp"
#include "tt02_core/cone.hpp"
#include "tt02_core/speed_planner.hpp"

namespace tt02 {
struct LaneFrame {                    // 인식 1프레임 (촬영 시각 차량좌표)
  double stamp = kNaN; Pose2 pose; double odo = 0; bool pose_ok = false; uint32_t seq = 0;
  Polyline center;                    // 추출기 경로
  bool has_left = false, has_right = false; Polyline left, right;   // 차로 경계 (추출기 xy)
  int left_yellow = -1, right_yellow = -1;   // 1 노랑, 0 아님(흰 점선), -1 미상. 코너 안쪽선 후보는 0 이 아닌 선만 (원본 left31/right31 규칙)
  std::vector<ObservedLine> observed; // 관측 차선 전체 ('Y' 노란 실선 / 'D' 흰 점선)
  double stop_line_x = kNaN, fork_x = kNaN;
};
struct SignFrame { double stamp = kNaN; uint32_t seq = 0; std::vector<Detection> dets; };
struct MotionState { double stamp = kNaN; Pose2 pose; double odo = 0, speed = 0, k_applied = 0; bool ok = false; };

struct DriveConfig {
  MissionConfig mission; SafetyConfig safety; AvoidConfig avoid;
  SpeedPI speed;                      // 속도 PI 이득 (Run78A speed_controller 값 기본)
  ConeConfig cone;                    // 라바콘 인식 (Run78A obstacle_gap cone_* 값)
  double lane_width = .52, lane_hold_m = .45, lane_hold_s = 1.2, lane_max_age = .50;
  double path_lat_accel = .09, path_decel = .60, cap_delay = .15, k_rate_max = 2.5;
  double blocked_ahead = 1.6, blocked_half = .20;
  double branch_min_m = .6, branch_max_m = 8.0;   // [Run80][가정] 갈림길 종료: 진입 후 최소 거리 + 정상 차로쌍 3프레임 / 최대 거리
  double obstacle_stop_gap = .15;     // [Run80][가정] 차로 점유물(회피 미확정) 앞 앞범퍼 정지 여유 [m]
  int steer_center_us = 1730;
};

enum class PathSource { None, Lane, Arc, Hold, Avoid, Cones, Branch, Parking };
const char* to_string(PathSource s);

struct ActivePath {                   // PathArbiter 단일 출력 (world)
  Polyline world; std::optional<ArcModel> arc; PathSource source = PathSource::None;
  double stamp = kNaN, odo = 0;       // 승인 시각/주행거리
  uint32_t seq = 0;
};

struct PlanTelemetry {
  double t = 0, ms = 0; std::string path_mode, speed_mode, stop_mode, reason, info, cap_source, corner_status, avoid_reason;
  const char* source = "none"; double v_cap = 0; int corner_dir = 0; bool lane_blocked = false, path_ok = false, new_lane = false;
  double stop_odo = kNaN; uint32_t lane_seq = 0, path_seq = 0;
  int cone_n = 0, cone_passed = 0; double cone_width = kNaN;   // 라바콘: 확정 콘 수(전방), 통과 수, 통로폭
};
struct ControlTelemetry {
  double t = 0, v_target = 0, v_allow = 0, speed = 0, k_cmd = 0, stop_rem = kNaN, scan_age = kNaN, pose_age = kNaN, s_free = 0;
  int throttle_us = 1500, steer_us = 1730; bool brake = false; const char* speed_source = ""; std::string safety_reason;
};

class DriveCore {
 public:
  explicit DriveCore(const DriveConfig& c);
  // 입력 (스레드 안전)
  void on_motion(const MotionState& m);
  void on_scan(const ScanFrame& s);
  void on_lane(const LaneFrame& f);
  void on_signs(const SignFrame& f);
  bool start();                          // 출발 명령
  void stop(const std::string& why);     // 정지 명령 (DONE + 정지 유지)
  // 주기 처리
  PlanTelemetry plan_tick(double now);
  int steer_tick(double now, double* k_cmd = nullptr);   // 반환 steer_us
  int control_tick(double now, ControlTelemetry* tel = nullptr);   // 반환 throttle_us
  bool started() const;
 private:
  struct Inputs { MotionState motion; std::optional<ScanFrame> scan; std::optional<LaneFrame> lane; std::optional<SignFrame> signs; uint32_t lane_seq_used = 0, sign_seq_used = 0; };
  RoadFrame road_from_lane(const LaneFrame& f, const Pose2& now_pose) const;
  DriveConfig c_;
  mutable std::mutex in_mu_; Inputs in_; PoseHistory hist_;
  // 계획 상태 (plan 스레드 전용)
  MissionSequencer mission_; CornerTracker corner_; CorridorPlanner avoid_;
  std::optional<LaneFrame> last_lane_; Polyline lane_good_world_; double lane_good_t_ = -1e18, lane_good_odo_ = 0; std::optional<ArcModel> lane_arc_;
  Polyline avoid_world_; bool avoid_ok_ = true, avoid_done_ = false; uint32_t path_seq_ = 0;
  ConeTracker cones_; double cone_scan_stamp_ = kNaN; std::vector<std::pair<double, Vec2>> cone_auth_;
  std::optional<std::pair<Pose2, double>> cone_prior_;   // 통로 중앙선 (world 점+방향, 폭)
  double branch_odo0_ = 0; int branch_pair_n_ = 0;
  PathRequest last_path_ = PathRequest::None; int cone_passed0_ = 0; double cone_clear_odo_ = kNaN; bool cone_exit_ = false;
  // 공유 출력 (plan -> steer/control)
  mutable std::mutex out_mu_; ActivePath active_; MissionPlan plan_; double plan_stamp_ = kNaN;
  // 제어 상태 (control 스레드 전용)
  SafetySupervisor sup_; SpeedPlanner speed_plan_; SpeedPI pi_; double last_ctrl_t_ = kNaN;
  SteerModel sm_; double k_state_ = 0; double last_k_cmd_ = 0;
};
}  // namespace tt02
