// Run80 DriveCore: ROS 비의존 주행 핵심. ROS 노드(tt02_drive)와 폐루프 시뮬레이터가 같은 코드를 사용한다.
// 스레드 모델(노드에서): 입력 콜백 -> on_*() (짧은 잠금, 복사만)
//   plan_tick  20 Hz : 미션 + 경로 생성 + TrajectoryPlanner  (무거운 계산, 입력 스냅샷으로 잠금 밖에서)
//   steer_tick 30 Hz : 현재 자세로 확정 경로 재추종 (geometric_track, 계획 시점 k 사용 안 함)
//   control_tick 50 Hz : SafetySupervisor + 속도 계획 + 속도 PI  (계획 지연과 무관)
// 주행 허가: start(now) 가 센서·차선·YOLO 준비와 외부 차단(dry_run 등)을 확인한 뒤 새 세대(gen)를 연다.
//   stop() 은 즉시 허가를 내리고 세대를 올린다 -> 이전 세대에서 계산 중이던 계획은 게시되지 않음.
//   재출발(start) 시 미션·경로 허가·속도 계획·PI 를 초기화하고, 새 세대의 첫 계획이 게시되기 전까지 중립.
#pragma once
#include <atomic>
#include <functional>
#include <mutex>
#include <optional>
#include "tt02_core/missions.hpp"
#include "tt02_core/trajectory_planner.hpp"
#include "tt02_core/speed_planner.hpp"

namespace tt02 {
struct ControlTelemetry {
  double filtered_speed = 0; bool retry_used = false;
  const char* speed_phase = "idle"; double speed_ref = 0, ff_us = 0, load_us = 0, demand_us = 0, stall_s = 0;
  double t = 0, v_target = 0, v_allow = 0, speed = 0, k_cmd = 0, stop_rem = kNaN, scan_age = kNaN, pose_age = kNaN, s_free = 0;
  int throttle_us = 1500, steer_us = 1730; bool brake = false; const char* speed_source = ""; std::string safety_reason;
  uint64_t gen = 0; uint32_t path_seq = 0; double scan_stamp = kNaN, motion_stamp = kNaN;   // 재현용: 이 명령 계산에 쓴 세대·경로·센서
};
struct SteerTelemetry { double k_cmd = 0; uint64_t gen = 0; uint32_t path_seq = 0; double motion_stamp = kNaN; };

struct StartResult { bool ok = false; std::string reason; };
struct InputStats {   // 입력 폐기·대기 사유 누계 (기록용)
  uint64_t scan_stale = 0, scan_no_pose = 0, scan_waited = 0, scan_wait_timeout = 0, scan_replaced = 0, lane_stale = 0, sign_stale = 0;
  uint64_t motion_stale = 0, clock_reset = 0;
};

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
  // steer_tick/control_tick: 계산은 잠금 밖. 명령 게시(sink)만 짧은 cmd 잠금 안에서 세대 확인 후 수행 -> 반환 = 실제 게시값
  int steer_tick(double now, double* k_cmd = nullptr, SteerTelemetry* tel = nullptr);   // 반환 steer_us
  int control_tick(double now, ControlTelemetry* tel = nullptr);   // 반환 throttle_us
  // 명령 게시 함수 (노드: ROS publish). stop() 은 허가 해제 후 같은 잠금에서 중립을 즉시 게시 ->
  // stop 이후 게시되는 마지막 명령은 항상 정지 측 명령 (노드 게시 순서 보장. 하드웨어 출력 순서는 별개)
  using CmdSink = std::function<void(int us)>;
  void set_command_sinks(CmdSink steer, CmdSink throttle);
  void set_pre_publish_hook(std::function<void()> h) { pre_publish_hook_ = std::move(h); }   // 시험 전용: 계산 후·게시 전 끼어들기
  uint64_t generation() const { return gen_pub_.load(); }
  bool started() const;
  ActivePath active_path() const { std::lock_guard<std::mutex> l(out_mu_); return active_; }   // 기록·시험용 확정 경로 사본
 private:
  struct Inputs { MotionState motion; std::optional<ScanFrame> scan; std::optional<LaneFrame> lane; std::optional<SignFrame> signs; uint32_t lane_seq_used = 0, sign_seq_used = 0;
                  uint64_t clock_epoch = 0; };   // clock_epoch: 시계 초기화 횟수 (계획 스레드가 직전 차선 프레임 폐기)
  bool bind_scan(ScanFrame& f) const;    // in_mu_ 보유 상태에서 호출
  bool pend_expired(double t_now_rx, double t_now_stamp) const;   // in_mu_ 보유 상태
  int steer_compute(double now, double* k_out, uint64_t* gen_out, SteerTelemetry* tel);
  int control_compute(double now, ControlTelemetry* tel, uint64_t* gen_out);
  int publish_cmd(bool throttle, int us, uint64_t gen_snap);
  double last_motion_rx_ = kNaN;           // in_mu_ 보호
  DriveConfig c_;
  mutable std::mutex in_mu_; Inputs in_; PoseHistory hist_; std::optional<ScanFrame> scan_pend_; InputStats st_;
  // 계획 상태 (plan 스레드 전용): 미션 모듈 + 경로 중재 + 직전 차선 프레임·경로 요청
  SceneHistory scene_; MissionManager missions_; std::optional<LaneFrame> last_lane_; PathRequest last_path_ = PathRequest::None;
  uint64_t plan_seen_gen_ = 0, plan_epoch_ = 0;
  // 공유 출력 (plan -> steer/control) + 주행 허가 (모두 out_mu_ 보호)
  mutable std::mutex out_mu_; ActivePath active_; MissionPlan plan_; double plan_stamp_ = kNaN;
  bool armed_ = false, ever_armed_ = false; uint64_t gen_ = 1, plan_gen_ = 0; std::string block_, stop_why_;
  std::atomic<uint64_t> gen_pub_{1};      // gen_ 사본 (out_mu_ 안에서 갱신). 게시 단계 세대 확인용
  // 명령 게시: cmd_mu_ 는 sink 호출 동안만 보유 (계산 중 보유 안 함 -> stop 지연 = 게시 1회 길이)
  std::mutex cmd_mu_; CmdSink sink_steer_, sink_thr_; std::function<void()> pre_publish_hook_;
  // 제어 상태 (control 스레드 전용)
  SafetySupervisor sup_; SpeedPlanner speed_plan0_, speed_plan_; SpeedPI pi0_, pi_; double last_ctrl_t_ = kNaN; uint64_t ctrl_gen_ = 0;
  // 조향 상태 (steer 스레드 전용). last_k_cmd_ 는 제어 기록에서 읽으므로 atomic
  SteerModel sm_; double k_state_ = 0; uint64_t steer_gen_ = 0; std::atomic<double> last_k_cmd_{0.};
};
}  // namespace tt02
