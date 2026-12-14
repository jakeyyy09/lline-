// Run80 R2 미션 모듈 (각 미션 = 독립 클래스, 자체 상태). 동작은 R2-A 시점 MissionSequencer + DriveCore 미션 분기와 동일하게 이관.
//   경로 미션: LaneFollow(기본) / Obstacle / Cones / Branch / Parking / Done
//   속도 미션: SlowZone / StopLine (경로와 무관하게 속도 상한·정지 목표만)
// MissionManager: 표지판 필터(CueFilter) + 진입 우선순위·잠금 + 활성 미션 갱신 + 속도 미션 + 경로 제공 미션 조회.
#pragma once
#include <memory>
#include "tt02_core/trajectory_planner.hpp"

namespace tt02 {
class LaneFollowMission : public PathMission {   // 기본 주행: 차선 기준경로 / 코너 원호 / 일시 유지(Hold)
 public:
  explicit LaneFollowMission(const DriveConfig& c);
  const char* name() const override { return "LANE"; }
  void reset() override;
  int lock() const override { return 0; }
  void perceive(const PlanContext&, MissionBoard&) override;
  void enter(const PlanContext&, MissionBoard&) override;   // (R3.1h) 공통 계획 모드 인계로 승인된 차선 경로 = 마지막 승인 차선 경로
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  TrajectoryGoal goal(const PlanContext&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override;
  bool verify(const PlanContext&, const MissionPlan&, const Polyline& local) const override;
  bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath& cur) const override;   // 일반 차선 경로만 (코너 안쪽선·원호·Hold 제외)
  void finalize(const PlanContext&, const ActivePath& next, MissionPlan&) const override;
 private:
  const DriveConfig& c_; CornerTracker corner_; int corner_dir_ = 0;
  std::optional<Polyline> cand_; std::optional<ArcModel> arc_cand_;   // 이번 주기 후보 (새 프레임에서만)
  double good_t_ = -1e18, good_odo_ = 0;                             // 마지막 승인 차선 경로
};

// (R3.1h) 경로 실제 추종 rollout 자세 (horizon 까지) -> 길이 [m]. 기본 경로 판단·복귀 후보 판단 공용 (같은 검사 구간)
double path_poses(const Polyline& local, double k, double speed, double horizon, std::vector<Pose2>& out, const ArcModel* arc = nullptr, bool lattice = false);
// (R3.1j) 점(차량좌표)이 자차 차로 통로(차로 중심 ±blocked_half, corridor_ahead 안)를 막음. 장애물 확인·진입 판단 공용. 코너 원호 추종 중 false
bool lane_corridor_hit(const PlanContext& c, const Polyline& pts, const DriveConfig& cfg);
class ObstacleMission : public PathMission {   // (R3.1h) 공통 계획 모드: 기본 경로 불안전(카메라 확인 장애물) 또는 목표 차로 부적합 -> LatticeSearch(목표 + 공통 제약)
 public:
  ObstacleMission(const DriveConfig& c, TrajectoryPlanner& planner);
  const char* name() const override { return "OBSTACLE"; }
  std::string mode() const override;
  void reset() override;
  int lock() const override { return 0; }   // 갈림길 경로가 공통 검증을 통과하면 갈림길이 인수 (장애물 포함 검증)
  void observe(const PlanContext&, MissionBoard&) override;
  bool trigger(const PlanContext&, const MissionBoard&) const override;
  const char* entry_reason() const override { return entry_ == 2 ? "lane_change" : "lidar_block+yolo"; }
  void enter(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  void advise_idle(const PlanContext&, const MissionBoard&, MissionPlan&) const override;
  TrajectoryGoal goal(const PlanContext&) override;
  void finalize(const PlanContext&, const ActivePath& next, MissionPlan&) const override;
 private:
  TrajectoryPlanner& planner_;
  std::optional<ArcModel> arc_;
  bool confirmed(const PlanContext& c) const;
  RoadFrame goal_road(const PlanContext& c) const;           // 도로 모델 + A/B 목표 차로 (섬 확인 시 목표 영역 필수)
  // 기본 경로 차체 영역 충돌: pts = 물체(여유 margin), lines = 섬 경계선(도로 경계 허용)
  bool base_hit(const MissionBoard& b, const Polyline& pts, const Polyline* lines = nullptr, double* free = nullptr) const;
  const DriveConfig& c_;
  mutable bool done_ = false;                 // 인계 경로가 이번 주기 실제 승인됨 (finalize)
  Polyline target_w_;   // (R3.1g) 카메라 확인 대상 점 기억 (world): 진입 판단 전용
  double obs_odo_ = kNaN, obs_t_ = -1e18, block_t_ = -1e18;
  int side_ = 0; Polyline isl_; std::optional<Polyline> lane_cand_;   // 이번 주기 MissionBoard 값 (목표 방향 / 섬 기억 / 차선 후보)
  bool goal_ = false;                         // 목표 차로 변경으로 진입 (기록용 모드·사유)
  mutable double failed_until_=-1e18, failed_stop_odo_=kInf;
  mutable int entry_ = 0;                     // 진입 근거: 1 카메라 확인 장애물, 2 목표 차로
  mutable double probe_t_ = kNaN; mutable std::string probe_reason_; mutable bool probe_obs_ = false;   // probe_obs_: 카메라 확인 장애물 근거의 시도
};

class ConeMission : public PathMission {   // 라바콘 통로 (카메라 승인 + LiDAR 추적, 두 콘 줄 = 주행 경계)
 public:
  explicit ConeMission(const DriveConfig& c);
  const char* name() const override { return "CONES"; }
  void reset() override;
  void perceive(const PlanContext&, MissionBoard&) override;
  bool trigger(const PlanContext&, const MissionBoard&) const override;
  const char* entry_reason() const override { return "cone_yolo_lidar"; }
  void enter(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  TrajectoryGoal goal(const PlanContext&) override;
  int lock() const override { return 1; }
 private:
  const DriveConfig& c_;
  ConeTracker cones_; double scan_stamp_ = kNaN; std::vector<std::pair<double, Vec2>> auth_;   // 인식 (유지)
  std::optional<std::pair<Pose2, double>> prior_;   // 통로 중앙선 (world 점+방향, 폭)
  bool corridor_ = false, exit_ = false; int passed0_ = 0; double clear_odo_ = kNaN, odo0_ = 0, block_ = -1e18;
};

class BranchMission : public PathMission {   // 갈림길: V(갈림) 판단과 A/B 방향 판단 분리 -> 둘 다 확정되면 선택 방향 외곽선 안쪽 offset 추종 (R3.1e)
 public:
  BranchMission(const DriveConfig& c, TrajectoryPlanner& planner);
  static constexpr size_t kAbFrames = 12;   // (R3.1h) [가정] A/B 창 최대 프레임 (정지 중 창 무한 누적 방지)
  const char* name() const override { return "BRANCH"; }
  std::string mode() const override { return "BRANCH:" + phase_; }
  void reset() override;
  void perceive(const PlanContext&, MissionBoard&) override;
  void observe(const PlanContext&, MissionBoard&) override;
  bool trigger(const PlanContext&, const MissionBoard&) const override;
  const char* entry_reason() const override { return "fork_and_sign"; }
  void enter(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  void annotate(const PlanContext&, const MissionBoard&, MissionPlan&) const override;
  void advise_idle(const PlanContext&, const MissionBoard&, MissionPlan&) const override;   // V 접근 감속 / 방향 미확인 정지·재탐색
  TrajectoryGoal goal(const PlanContext&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override;
  bool verify(const PlanContext&, const MissionPlan&, const Polyline& local) const override;   // (R3.1h) 공통 검증 (LiDAR + 섬 경계)
  void finalize(const PlanContext&, const ActivePath& next, MissionPlan&) const override;   // (R3.1i) 인계 경로 실제 승인 확인
 private:
  Polyline island(const PlanContext& c) const;               // (R3.1h) 섬 경계 기억 (현재 차량좌표) = 경계선 제약 (도로 경계와 같은 허용)
  void add_island(const PlanContext& c, const std::vector<Polyline>& legs_local);   // 이번 프레임 관측 다리 (같은 선의 이전 관측은 교체)
  void forget_fork() { fork_n_ = 0; apex_odo_ = kNaN; }
  int side() const { return choice_ ? (((choice_ == 'A') == c_.mission.branch_a_left) ? 1 : -1) : 0; }
  // (R3.1e) 외곽선 (현재 차량좌표): 진입 후 = 추적 중인 외곽선(outer_w_), 진입 전 = 선택 방향 가장 바깥 노란선(근거리 끝점 기준)
  std::optional<Polyline> outer_now(const PlanContext& c) const;
  TrajectoryPlanner& planner_;
  bool branch_clear(const PlanContext& c, double* s_first = nullptr) const;
  const DriveConfig& c_; std::string phase_ = "committed";
  // 방향 판단 (A/B 표지판만, 기본 방향 없음)
  char choice_ = 0; std::string choice_why_;
  // V 판단 (V 관측 + 거부: 점선쌍 3차로 / 카메라 장애물 장면 / 카메라-LiDAR 장애물 매칭). (R3.1d) 차로 막힘은 V 거부가 아니라 분기 경로 충돌 검사로 판단
  int fork_n_ = 0; double apex_odo_ = kNaN; std::string veto_; double veto_t_ = -1e18, veto_odo_ = 0;
  double rejected_apex_ = kNaN;   // 거부된 V 꼭짓점(odo): 같은 꼭짓점(±.30 m)은 통과할 때까지 다시 V 로 해석하지 않음
  bool rejected_cam_ = false;     // (R3.1d) 그 거부가 카메라 장애물 장면·매칭 근거 -> A/B 방향 확정 시 해제
  double cool_ = -1e18; bool exit_ = false;
  // (R3.1e) 외곽선 추적(world) / 역 V 연속 관측 수·관측 이력 / 종료 조건 동시 만족 시작 시각
  Polyline outer_w_; bool outer_new_ = false; int rv_n_ = 0; bool rv_seen_ = false; double ok_t0_ = kNaN;
  double enter_t_ = -1e18;   // (R3.1h) 진입 시각 (진입 직후 직전 확정 경로 유지 기준)
  // (R3.1i) 합류 단계: 인계 경로(world, 현재 경로와 같은 통로인 차선 추종 후보) / 합류 경로(world, 현재 경로 -> 차선 후보 연결) / 상태(기록) / 인계 경로 실제 승인(finalize)
  std::optional<Polyline> exit_reference_; std::optional<ArcModel> exit_arc_; mutable bool done_ = false;
  // (R3.1h) A/B 거리 창 (주행거리, A 신뢰도, B 신뢰도) / 마지막 A/B 검출 주행거리 / 확인된 섬 경계 기억(world) / 공통 검증기
  std::vector<std::array<double, 3>> ab_; double ab_odo_ = -1e18; Polyline island_w_;
  bool fork_confirmed() const { return fork_n_ >= c_.mission.fork_confirm && std::isfinite(apex_odo_); }
};

class ParkingMission : public PathMission {   // 주차 표지판 -> 개루프 조향 단계 (전·후진, 안전검사는 공통)
 public:
  explicit ParkingMission(const DriveConfig& c);
  const char* name() const override { return "PARKING"; }
  void reset() override;
  void observe(const PlanContext&, MissionBoard&) override;
  int priority() const override { return 2; }
  bool trigger(const PlanContext&, const MissionBoard&) const override { return seen_; }
  const char* entry_reason() const override { return "parking_sign"; }
  void enter(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
 private:
  const DriveConfig& c_; bool seen_ = false; size_t step_ = 0; double step_odo0_ = 0, pause_t_ = kNaN;
};

class DoneMission : public PathMission {   // 완료: 정지 유지
 public:
  const char* name() const override { return "DONE"; }
  void reset() override {}
  int lock() const override { return 99; }
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan& p) override;
};

class SlowZoneMission {   // 서행 구간 (road_slow 지면표시 -> 종료선 통과까지 v_cruise*slow_ratio)
 public:
  explicit SlowZoneMission(const DriveConfig& c);
  void reset();
  void update(const PlanContext&, MissionBoard&, MissionPlan&);
  const std::string& mode() const { return mode_; }
  void start_slow() { mode_ = "SLOW"; t0_ = 0; mark_station_ = -1e9; }
 private:
  const DriveConfig& c_; std::string mode_ = "NORMAL"; double cool_ = -1e18, t0_ = 0, mark_station_ = kNaN;
  StopTracker exit_; double pend_w_ = kNaN, pend_t_ = -1e18; int pend_n_ = 0;
};

class StopLineMission {   // 횡단보도·신호 정지선 (촬영 시각 odo 기준 정지선 -> odo 정지 목표)
 public:
  explicit StopLineMission(const DriveConfig& c);
  void reset();
  void update(const PlanContext&, MissionBoard&, MissionPlan&);
  const std::string& mode() const { return mode_; }
  const StopTracker& tracker() const { return trk_; }
 private:
  const DriveConfig& c_; std::string mode_ = "NONE"; StopTracker trk_;
  double cool_ = -1e18, arm_odo_ = 0, t_stop_ = 0, stopped_t_ = kNaN; bool light_seen_ = false;
};

class MissionManager {
 public:
  TrajectoryPlanner planner;
  explicit MissionManager(const DriveConfig& c);
  void reset();                                         // 재출발: 모든 미션 판단 상태 초기화 (인식 추적 유지)
  void perceive(const PlanContext& c, PlanTelemetry& tel);   // 매 주기 (허가 무관)
  MissionPlan update(const PlanContext& c, PlanTelemetry& tel);   // 주행 허가 중에만
  PathMission* provider(PathRequest r);                 // 이 경로 요청을 담당하는 미션 (Parking/None: nullptr)
 private:
  void apply_start_state();
  void base_path(const PlanContext& c);         // (R3.1h) 기본 경로 rollout 자세 -> MissionBoard (매 주기 1회)
  void sense_obstacles(const PlanContext& c);   // 새 표지판 프레임: 카메라 장애물 장면 + 카메라-LiDAR 매칭 -> MissionBoard
  void switch_to(PathMission* m, const PlanContext& c, const std::string& why, bool call_enter = true);
  const DriveConfig& c_; MissionBoard board_;
  LaneFollowMission lane_; ObstacleMission obstacle_; ConeMission cones_; BranchMission branch_; ParkingMission parking_; DoneMission done_;
  SlowZoneMission slow_; StopLineMission stop_;
  PathMission* active_ = nullptr;
};
}  // namespace tt02
