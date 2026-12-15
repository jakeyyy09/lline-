// Run80 R4 공통 플랫폼 ↔ 미션 인터페이스.
// 공통 플랫폼(DriveCore): 입력·주행 허가 / LocalScene(도로 모델) / TrajectoryPlanner / SafetySupervisor / 속도 계획·PI.
// 미션: 하나의 인터페이스(PathMission)를 구현하는 독립 클래스. 미션은 자체 상태를 갖고 표준 출력만 낸다
//   - 경로 요청(PathRequest) + 목표·제약(goal) + 기존 경로 유지 판단(keep)
//   - 속도 상한 / 정지 목표(StopTarget) / 정지 유지 / 개루프 조향(주차)
//   - 종료(MissionNext)
// 미션은 하드웨어·안전검사를 직접 바꾸지 않는다. 미션 간 공유는 MissionBoard 의 명시된 값만.
#pragma once
#include <optional>
#include <string>
#include <vector>
#include "tt02_core/lattice.hpp"
#include "tt02_core/cone.hpp"
#include "tt02_core/corner.hpp"
#include "tt02_core/lane.hpp"
#include "tt02_core/mission.hpp"
#include "tt02_core/pose_history.hpp"
#include "tt02_core/safety.hpp"
#include "tt02_core/scan.hpp"
#include "tt02_core/speed_control.hpp"

namespace tt02 {
// ---------------- 입력 프레임 ----------------
struct LaneFrame {                    // 인식 1프레임 (촬영 시각 차량좌표)
  double stamp = kNaN; Pose2 pose; double odo = 0; bool pose_ok = false; uint32_t seq = 0;
  Polyline center;                    // 추출기 경로
  bool has_left = false, has_right = false; Polyline left, right;   // 차로 경계 (추출기 xy)
  int left_yellow = -1, right_yellow = -1;   // 1 노랑, 0 아님(흰 점선), -1 미상. 코너 안쪽선 후보는 0 이 아닌 선만 (원본 left31/right31 규칙)
  std::vector<ObservedLine> observed; // 관측 차선 전체 ('Y' 노란 실선 / 'D' 흰 점선)
  double stop_line_x = kNaN, fork_x = kNaN;
  Vec2 approach{};  // incoming paint tangent before a repaired offset fold
};
struct SignFrame { double stamp = kNaN; uint32_t seq = 0; std::vector<Detection> dets; };
struct MotionState { double stamp = kNaN; Pose2 pose; double odo = 0, speed = 0, k_applied = 0; bool ok = false;
  double rx = kNaN; };   // rx: 노드 수신 시각 (ROS 시계). 시계 초기화와 늦게 도착한 메시지 구분용 (없으면 stamp 순서만 사용)

// ---------------- 설정 ----------------
// TrajectoryPlanner 경로 전환 기준. Run78A path_arbiter.select 의 구조(.55 s/.18 m 유지, .24 m 공통구간, .12 m 같은 통로)를 따르고,
// 조향 점프 기준은 Run80 추종 법칙(geometric_track) 기준으로 다시 정함 [가정, 실차 미검증]
struct ContinuityConfig {
  double track_dev = .15;                  // [가정] 신규 경로 승인: 현재 곡률에서 실제 추종 rollout 의 경로 이탈 증가 상한 [m] (추종 가능성·조향 전환).
                                           //   합성 시험 정상 승인 경로 최대: 차선·회피 .084, 갈림길 진입 .123 -> .15 (차로 반폭 .26 - 차체 반폭 .09 = .17 이내)
  double track_check_m = 1.0;              // [가정] 위 rollout 거리 상한 [m]
  double equiv_age = .55, equiv_m = .18;   // 기존 경로 재사용·연결 대상 최대 경과 [s]·주행거리 [m] (Run78A)
  double near_x = 1.25;                    // 비교 근거리 범위 x [m] (연결점 탐색 상한 1.15 m + 여유)
  double overlap_min = .24, corridor_tol = .12;   // 공통구간 최소 [m], 같은 통로 최대 횡차 [m] (Run78A)
  double equiv_tol = .015;                 // [가정] 동등 후보 최대 횡차 [m]: 이하이면 기존 경로 유지(재계획 억제)
  double blend_dk = .10;                   // [가정] 직접 전환 시 조향명령 곡률 점프 [1/m] 이상이면 G2 연결 검토
  double blend_gain = .05;                 // [가정] 연결 경로 채택 최소 개선 [1/m]
  double k_rate = 2.5;                     // 곡률 변화율 한계 (|dk/ds|*v) [1/m/s] (Run76/78A path_k_rate)
};

struct DriveConfig {
  Footprint fp;                       // 차량 외곽 단일 출처: LiDAR 자기차체 필터·SafetySupervisor·LatticeSearch·미션 앞/뒤 기준 공용
                                      // (조향 응답·곡률 한계는 vehicle_model.hpp 단일 출처 SteerModel 공용)
  MissionConfig mission; SafetyConfig safety; AvoidConfig avoid; ContinuityConfig arbiter;
  SpeedPI speed;                      // R4.0e 전진 제어, 제동 및 후진
  ConeConfig cone;                    // 라바콘 인식 (Run78A obstacle_gap cone_* 값)
  double lane_width = .52, lane_hold_m = .45, lane_hold_s = 1.2, lane_max_age = .50;
  double path_lat_accel = .09, path_decel = .60, cap_delay = .15, k_rate_max = 2.5;
  double blocked_ahead = 1.6, blocked_half = .20;
  double corridor_ahead = 2.0;   // (R3.1j) [가정] 카메라 확인 장애물의 차로 통로 막힘 판정 전방 거리 [m] (확인·진입 판단 전용. 감속·정지 판단은 기존 blocked_ahead)
  double obstacle_stop_gap = .15;     // [Run80][가정] 차로 점유물(회피 미확정) 앞 앞범퍼 정지 여유 [m]
  double road_max_age = 1.2, road_max_m = 1.0;   // [가정] 도로 모델(최근 차선 관측) 유효시간 [s]·유효거리 [m]: 모든 미션 공통
  double start_sign_max_age = 1.0;    // [가정] 출발 조건: YOLO 표지판 프레임 최신성 [s]
  double scan_wait_max = .10;         // [가정] 스캔 시각 자세 대기 상한 [s] (초과 시 폐기 scan_wait_timeout. 스캔 유효 0.30 s 와 별개)
  double motion_late_max = .50;       // [가정] 수신 시각 대비 자세 stamp 지연 상한 [s]: 시계 초기화 판정 (stamp≈수신시각인데 이력이 더 새로우면 초기화)
  int steer_center_us = 1730;
};

// ---------------- 경로 ----------------
enum class PathSource { None, Lane, Arc, Hold, Avoid, Cones, Branch, Parking };
const char* to_string(PathSource s);
struct ActivePath {                   // TrajectoryPlanner 단일 출력 (world)
  bool lattice = false; double speed_limit = kInf;
  Polyline world; std::optional<ArcModel> arc; PathSource source = PathSource::None;
  double stamp = kNaN, odo = 0;       // 승인 시각/주행거리
  uint32_t seq = 0;
};

struct PlanTelemetry {
  double t = 0, ms = 0; std::string path_mode, speed_mode, stop_mode, reason, info, cap_source, corner_status, avoid_reason;
  const char* source = "none"; const char* arbiter = "none"; double v_cap = 0; int corner_dir = 0; bool lane_blocked = false, path_ok = false, new_lane = false;
  double stop_odo = kNaN; uint32_t lane_seq = 0, path_seq = 0;
  Polyline path;                      // 확정 경로 (현재 차량좌표, .10 m 간격, 최대 40점) - 기록·표시용
  int cone_n = 0, cone_passed = 0; double cone_width = kNaN;   // 라바콘: 확정 콘 수(전방), 통과 수, 통로폭
  // (R3.1) 사후 분석용 수치: 막힘 판정, 도로 모델 대비 차량 자세, 경로 거부 사유
  bool path_blocked = false; double block_s = kNaN, path_block_s = kNaN;
  double road_dl = kNaN, road_dr = kNaN, veh_d = kNaN, veh_h = kNaN;   // 도로 모델 경계 [m], 차량 횡위치 [m]·방향 [rad] (차로 중심선 기준, +좌)
  const char* arb_reject = "";        // 신규 경로 거부 검사: verify(미션 안전·경계) / track(추종 가능성)
  double arb_dev = kNaN;              // 추종 가능성 rollout 최대 이탈 증가 [m]
};

// ---------------- 공통 도로 모델 (LocalSceneModel) ----------------
// 승인된 기준선과 좌우 실측 경계의 수명은 독립적이다. ok는 기준선의 유효성이다.
struct LocalScene {
  RoadFrame frame; bool ok = false;
  Polyline observed, occupied;  // latest scan vs short-lived, pose-compensated union
  bool stable=true, scan_fresh=false;
  bool held = false, expired = false;
  // (R4.0i) 확정 도로 만료(형상 변경 확인 대기) 중 최신 차선 프레임의 미확정 도로. 새 경로 계획에는 쓰지 않고,
  //   기존 경로를 매 주기 다시 검증하는 데만 사용 (비면 없음)
  RoadFrame unconfirmed;
  std::optional<ScanFrame> previous_scan;
  // Distance on this rollout before the swept front enters unobserved space.
  static double visible(const ScanFrame&, const Pose2&, const std::vector<Pose2>&, const Footprint&, double margin,
                        const ScanFrame* previous = nullptr, bool starting = false);
  double heading=0;
  double lane_d = 0;                  // 자차가 속한 차로 중심 횡위치 (frame.center 기준)
  bool blocked = false;               // 자차 차로 전방 점유 (LiDAR, 차선 모델 차로 중심 기준) - (R3.1h) 기록용 진단값 (판단은 기본 경로 차체 영역 검사)
  double block_s = kNaN;              // 첫 점유 위치 [m] (차로 기준)
  static void repair_guide(LaneFrame&, double width);
  static LocalScene build(const LaneFrame* last, const Pose2& P, double odo, double now, const Polyline& pts, const DriveConfig& c);
};

// ---------------- 계획 1주기 공통 입력 ----------------
class SceneHistory {
 public:
  LocalScene update(const LaneFrame*, const ScanFrame*, const Pose2&, double odo, double now, const DriveConfig&);
 private:
  struct Return { Vec2 world; double stamp; };
  std::vector<Return> memory_;
  struct EdgeTrack {  // (R4.0i) world 좌표 누적 경계: 점마다 관측 주행거리(seen)
    Polyline world;
    std::vector<double> seen;
    double stamp = -kInf, odo = 0;
  };
  EdgeTrack sides_[2];
  std::optional<ScanFrame> last_scan_, previous_scan_;
  double scan_stamp_ = -kInf;
  std::optional<LaneFrame> accepted_, pending_;
  int consistent_ = 0;
};

struct PlanContext {
  double t = 0, odo = 0, speed = 0, k = 0; Pose2 pose;   // 계획 시점 (k: 실제 적용 곡률)
  const LaneFrame* new_lane = nullptr;    // 이번 주기에 처음 처리하는 차선 프레임 (없으면 nullptr)
  const LaneFrame* last_lane = nullptr;   // 최근 차선 프레임
  const SignFrame* new_signs = nullptr;   // 이번 주기에 처음 처리하는 표지판 프레임
  const ScanFrame* scan = nullptr;        // 최신 유효 스캔 (스캔 시각 좌표·자세 결합됨)
  const Polyline* pts = nullptr;          // 최신 스캔 점 (현재 차량좌표)
  const LocalScene* road = nullptr;
  const PoseHistory* hist = nullptr;
  const ActivePath* active = nullptr;     // 현재 확정 경로 (TrajectoryPlanner 결정 전)
  double previous_cmd = kNaN;
  PathRequest last_path = PathRequest::None;   // 직전 주기 경로 요청
};

// 표지판 검출 필터 + 디바운스 (Run78A Mission._filter_dets 이식). 모든 미션 공통
class CueFilter {
 public:
  explicit CueFilter(const MissionConfig& c);
  void update(double t, const std::vector<Detection>* new_dets);   // new_dets: 이번 주기 새 프레임 (없으면 nullptr)
  bool confirmed(const std::vector<std::string>& cs) const { return deb_.confirmed(cs); }
  std::string which(const std::vector<std::string>& cs) const { return deb_.which(cs); }
  void drop(const std::vector<std::string>& cs) { deb_.drop(cs); }
  const std::vector<Detection>& dets() const { return dets_; }   // 최근 새 프레임의 필터 통과 검출
 private:
  const MissionConfig* c_; Debouncer deb_; std::vector<Detection> dets_;
};

// 미션 간 공유 값 (명시된 것만). MissionManager 소유
struct MissionBoard {
  explicit MissionBoard(const MissionConfig& c) : cues(c) {}
  CueFilter cues;
  std::string reason = "init";        // 최근 상태 전이 사유 (기록용)
  const char* active = "LANE";        // 활성 경로 미션 이름
  bool cone_corridor = false;         // 라바콘 통로 기하 관측 중 (장애물 미션 진입 억제)
  bool stop_pending = false;          // 정지선 미션 진행 중 (서행 종료선 판정 보류)
  // 이번 주기 새 표지판 프레임 기준 (없으면 false/0): 카메라 obstacle 장면, LiDAR 군집과 유일 매칭된 obstacle 수
  bool obstacle_scene = false; int obstacle_matched = 0;
  bool obstacle_blocking = false;   // (R3.1d) 카메라 매칭 군집 자체가 기존 막힘 판정(lane_blocked / 원호 path_blocked)에 걸림
  Polyline obstacle_pts;            // (R3.1g) 이번 새 프레임에서 카메라 obstacle 과 유일 매칭된 LiDAR 군집 점 (현재 차량좌표)
  // (R3.1h) 기본 경로(현재 확정 경로) 실제 추종 rollout 자세 (blocked_ahead 까지, 매 주기 1회): 장애물 확인·진입·감속 판단 공용 (차체 영역 검사)
  std::vector<Pose2> base_poses; double base_len = 0;
  int target_side = 0;              // (R3.1h) A/B 목표 방향 (+1 왼쪽 / -1 오른쪽 / 0 미확정) - BranchMission
  Polyline island_w;                // (R3.1h) 확인된 섬 경계 관측 기억 (world) - BranchMission. 충돌 검증 공통 제약 (SafetySupervisor 미사용)
  std::optional<Polyline> lane_cand;   // (R3.1h) 이번 차선 프레임의 차선 추종 후보 (world, 원호는 표본) - LaneFollow
  std::optional<ArcModel> lane_arc;
  bool branch_merge = false;        // (R3.1i) 갈림길 합류 단계(BRANCH:exit): 차선 추종 후보·코너 추적 유지 (인계 후보) - BranchMission
  int goal_state = 0;               // (R3.1h) 공통 계획기 직전 목표 상태 (AvoidPlan::goal_state) - ObstacleMission
  PlanTelemetry* tel = nullptr;
};

enum class MissionNext { Stay, Lane, Done };
struct MissionResult { MissionNext next = MissionNext::Stay; std::string why; };

// 경로 미션 인터페이스
// Missions supply observations, target corridor, and permission to return to
// the base reference. Only TrajectoryPlanner constructs executable motion.
struct TrajectoryGoal {
  RoadFrame road;
  Polyline lines, remembered;
  std::optional<Polyline> reference;  // world
  std::optional<ArcModel> arc;
  PathSource source = PathSource::None;
  bool search = false, resume = false;
};
class PathMission {
 public:
  virtual ~PathMission() = default;
  virtual const char* name() const = 0;
  virtual std::string mode() const { return name(); }                       // 기록용 모드 문자열
  virtual void reset() = 0;                                                   // 재출발: 판단 상태 초기화 (인식 추적기는 유지)
  virtual void perceive(const PlanContext&, MissionBoard&) {}                 // 매 주기·비활성 포함: 인식 추적 (미션 판단 전)
  virtual void observe(const PlanContext&, MissionBoard&) {}                  // 매 주기·비활성 포함: 표지판 필터 후 단서 기억
  virtual int priority() const { return 1; }                                  // 진입 우선순위: 활성 미션 lock() 보다 커야 진입
  virtual int lock() const { return 3; }                                      // 활성 중 다른 미션 진입 차단 수준
  virtual bool trigger(const PlanContext&, const MissionBoard&) const { return false; }
  virtual const char* entry_reason() const { return name(); }                // 진입 사유 (기록용)
  virtual void enter(const PlanContext&, MissionBoard&) {}
  virtual MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) = 0;
  virtual void annotate(const PlanContext&, const MissionBoard&, MissionPlan&) const {}   // 매 주기 계획 주석 (활성 무관)
  virtual void advise_idle(const PlanContext&, const MissionBoard&, MissionPlan&) const {} // 기본 주행(LANE) 중 속도 권고
  // 경로 제공: 이 미션이 담당하는 PathRequest 에 대해서만 호출
  virtual TrajectoryGoal goal(const PlanContext&) { return {}; }
  virtual bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const { (void)cur; return false; }
  // TrajectoryPlanner 연결(G2)·기존 경로 재사용용: 미션 고유 검증 (현재 차량좌표 경로) / 연결 허용 여부 (기본 불허)
  virtual bool verify(const PlanContext&, const MissionPlan&, const Polyline& local) const { return usable_path(local, .50, 6); }
  virtual bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath& cur) const { (void)cur; return false; }
  virtual void finalize(const PlanContext&, const ActivePath& next, MissionPlan&) const { (void)next; }
};

inline ActivePath make_path(Polyline w, PathSource s, const PlanContext& c, std::optional<ArcModel> arc = std::nullopt) {
  ActivePath a; a.world = std::move(w); a.source = s; a.arc = arc; a.stamp = c.t; a.odo = c.odo; return a;
}
// 현재 자세 기준 경로 잔여 길이
inline double path_ahead(const ActivePath& a, const Pose2& P) {
  if (a.world.size() < 2) return 0.;
  Polyline l = to_local(P, a.world); return length(l) - project(l, {0, 0}).station;
}
}  // namespace tt02
