// Run80 DriveCore: ROS 비의존 주행 핵심. ROS 노드(tt02_drive)와 폐루프 시뮬레이터가 같은 코드를 사용한다.
// 스레드 모델(노드에서): 입력 콜백 -> on_*() (짧은 잠금, 복사만)
//   plan_tick  20 Hz : 미션 + 경로 생성 + PathArbiter  (무거운 계산, 입력 스냅샷으로 잠금 밖에서)
//   steer_tick 30 Hz : 현재 자세로 확정 경로 재추종 (geometric_track, 계획 시점 k 사용 안 함)
//   control_tick 50 Hz : SafetySupervisor + 속도 계획 + 속도 PI  (계획 지연과 무관)
// 주행 허가: start(now) 가 센서·차선·YOLO 준비와 외부 차단(dry_run 등)을 확인한 뒤 새 세대(gen)를 연다.
//   stop() 은 즉시 허가를 내리고 세대를 올린다 -> 이전 세대에서 계산 중이던 계획은 게시되지 않음.
//   재출발(start) 시 미션·경로 허가·속도 계획·PI 를 초기화하고, 새 세대의 첫 계획이 게시되기 전까지 중립.
#pragma once
#include <atomic>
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
  double road_max_age = 1.2, road_max_m = 1.0;   // [가정] 도로 모델(최근 차선 관측) 유효시간 [s]·유효거리 [m]: 모든 미션 공통
  double start_sign_max_age = 1.0;    // [가정] 출발 조건: YOLO 표지판 프레임 최신성 [s]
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

struct StartResult { bool ok = false; std::string reason; };
struct InputStats { uint64_t scan_stale = 0, scan_no_pose = 0, scan_waited = 0, lane_stale = 0, sign_stale = 0; };

class DriveCore {
 public:
  explicit DriveCore(const DriveConfig& c);
  // 입력 (스레드 안전). 시각이 직전 수신보다 같거나 이전이면 버림 (오래된 입력이 새 입력을 덮어쓰지 않음)
  void on_motion(const MotionState& m);
  void on_scan(ScanFrame s);             // 스캔 시각 자세는 내부 PoseHistory 보간으로 결합. 자세 미도착이면 대기(직전 정상 스캔 유지), 외삽 없음
  void on_lane(const LaneFrame& f);
  void on_signs(const SignFrame& f);
  StartResult start(double now);         // 출발 요청: 준비 확인 후 새 세대 허가 (stop 이후 재출발 포함)
  void stop(const std::string& why);     // 즉시 허가 해제 + 세대 증가 (정지 래치)
  void set_start_block(const std::string& reason);   // 외부 출발 차단 사유 (예: dry_run). 빈 문자열 = 없음
  std::string readiness(double now) const;            // 출발 준비 상태: 빈 문자열 = 준비됨, 아니면 사유 (상태 표시용)
  InputStats input_stats() const;
  // 주기 처리
  PlanTelemetry plan_tick(double now);
  int steer_tick(double now, double* k_cmd = nullptr);   // 반환 steer_us
  int control_tick(double now, ControlTelemetry* tel = nullptr);   // 반환 throttle_us
  bool started() const;
 private:
  struct Inputs { MotionState motion; std::optional<ScanFrame> scan; std::optional<LaneFrame> lane; std::optional<SignFrame> signs; uint32_t lane_seq_used = 0, sign_seq_used = 0; };
  RoadFrame road_from_lane(const LaneFrame& f, const Pose2& now_pose) const;
  bool bind_scan(ScanFrame& f) const;    // in_mu_ 보유 상태에서 호출
  void reset_plan_state();               // 새 세대 시작 시 (plan 스레드)
  DriveConfig c_;
  mutable std::mutex in_mu_; Inputs in_; PoseHistory hist_; std::optional<ScanFrame> scan_pend_; InputStats st_;
  // 계획 상태 (plan 스레드 전용)
  MissionSequencer mission_; CornerTracker corner_; CorridorPlanner avoid_;
  std::optional<LaneFrame> last_lane_; Polyline lane_good_world_; double lane_good_t_ = -1e18, lane_good_odo_ = 0; std::optional<ArcModel> lane_arc_;
  Polyline avoid_world_; bool avoid_ok_ = true, avoid_done_ = false; uint32_t path_seq_ = 0;
  ConeTracker cones_; double cone_scan_stamp_ = kNaN; std::vector<std::pair<double, Vec2>> cone_auth_;
  std::optional<std::pair<Pose2, double>> cone_prior_;   // 통로 중앙선 (world 점+방향, 폭)
  double branch_odo0_ = 0; int branch_pair_n_ = 0;
  PathRequest last_path_ = PathRequest::None; int cone_passed0_ = 0; double cone_clear_odo_ = kNaN; bool cone_exit_ = false;
  uint64_t plan_seen_gen_ = 0;
  // 공유 출력 (plan -> steer/control) + 주행 허가 (모두 out_mu_ 보호)
  mutable std::mutex out_mu_; ActivePath active_; MissionPlan plan_; double plan_stamp_ = kNaN;
  bool armed_ = false, ever_armed_ = false; uint64_t gen_ = 1, plan_gen_ = 0; std::string block_, stop_why_;
  // 제어 상태 (control 스레드 전용)
  SafetySupervisor sup_; SpeedPlanner speed_plan0_, speed_plan_; SpeedPI pi0_, pi_; double last_ctrl_t_ = kNaN; uint64_t ctrl_gen_ = 0;
  // 조향 상태 (steer 스레드 전용). last_k_cmd_ 는 제어 기록에서 읽으므로 atomic
  SteerModel sm_; double k_state_ = 0; uint64_t steer_gen_ = 0; std::atomic<double> last_k_cmd_{0.};
};
}  // namespace tt02
