// Run80 R2 미션 모듈 (각 미션 = 독립 클래스, 자체 상태). 동작은 R2-A 시점 MissionSequencer + DriveCore 미션 분기와 동일하게 이관.
//   경로 미션: LaneFollow(기본) / Obstacle / Cones / Branch / Parking / Done
//   속도 미션: SlowZone / StopLine (경로와 무관하게 속도 상한·정지 목표만)
// MissionManager: 표지판 필터(CueFilter) + 진입 우선순위·잠금 + 활성 미션 갱신 + 속도 미션 + 경로 제공 미션 조회.
#pragma once
#include <memory>
#include "tt02_core/mission_api.hpp"

namespace tt02 {
// 회피·라바콘 공통: CorridorPlanner 경로 생성 + 실패 시 기존 경로 최신 스캔 재검증 (유효하면 유지, 아니면 경로 없음)
// 이전 경로는 PathArbiter 확정 경로(c.active, 같은 출처일 때)만 사용 (미션 내부 사본 없음)
class CorridorPath {
 public:
  CorridorPlanner planner; bool ok = true; RoadFrame rf;   // rf: 이번 주기 계획 기준 도로 (verify 공용)
  void reset() { ok = true; rf = RoadFrame{}; edge_n_ = end_n_ = 0; }
  // 기존 확정 경로 우선: 남은 전체 구간을 최신 스캔으로 검증(충돌·추종 실패·근접 이격은 즉시 재계획, 도로 경계·끝 정렬은 연속 프레임 확인)해
  // 유지 가능하면 DP 재계획 없이 유지(ok, nullopt). 아니면 기존 CorridorPlanner DP 로 새 경로 생성 -> world 경로 반환.
  // 새 경로 실패 시 기존 확정 경로를 최신 스캔으로 재검증(ok)
  std::optional<Polyline> step(const RoadFrame& road, const PlanContext& c, PathSource src, std::string* reason);
  bool verify(const PlanContext& c, const Polyline& local) const;
  const char* last = "";            // 직전 판정 (기록용): kept / replan_* / new / fail
 private:
  int edge_n_ = 0, end_n_ = 0;       // 도로 경계·끝 정렬 위반 연속 차선 프레임 수
};

class LaneFollowMission : public PathMission {   // 기본 주행: 차선 기준경로 / 코너 원호 / 일시 유지(Hold)
 public:
  explicit LaneFollowMission(const DriveConfig& c);
  const char* name() const override { return "LANE"; }
  void reset() override;
  int lock() const override { return 0; }
  void perceive(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  std::optional<ActivePath> propose(const PlanContext&, const MissionPlan&, PlanTelemetry&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override;
  bool verify(const PlanContext&, const MissionPlan&, const Polyline& local) const override;
  bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath& cur) const override;   // 일반 차선 경로만 (코너 안쪽선·원호·Hold 제외)
  void finalize(const PlanContext&, const ActivePath& next, MissionPlan&) const override;
 private:
  const DriveConfig& c_; CornerTracker corner_; int corner_dir_ = 0;
  std::optional<Polyline> cand_; std::optional<ArcModel> arc_cand_;   // 이번 주기 후보 (새 프레임에서만)
  double good_t_ = -1e18, good_odo_ = 0;                             // 마지막 승인 차선 경로
};

class ObstacleMission : public PathMission {   // 차로 점유물 회피 (LiDAR 막힘 + YOLO obstacle)
 public:
  explicit ObstacleMission(const DriveConfig& c);
  const char* name() const override { return "OBSTACLE"; }
  void reset() override;
  void observe(const PlanContext&, MissionBoard&) override;
  bool trigger(const PlanContext&, const MissionBoard&) const override;
  const char* entry_reason() const override { return "lidar_block+yolo"; }
  void enter(const PlanContext&, MissionBoard&) override;
  MissionResult update(const PlanContext&, MissionBoard&, MissionPlan&) override;
  void advise_idle(const PlanContext&, const MissionBoard&, MissionPlan&) const override;
  std::optional<ActivePath> propose(const PlanContext&, const MissionPlan&, PlanTelemetry&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override { return gen_.ok && cur.world.size() > 1; }
  bool verify(const PlanContext& c, const MissionPlan&, const Polyline& l) const override { return gen_.verify(c, l); }
  bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath&) const override { return true; }
 private:
  bool confirmed(const PlanContext& c) const;
  // (R3.1g) 회피 대상 = 카메라 obstacle 과 매칭된 LiDAR 군집 점 기억(world). 진입·종료의 막힘 판정을 같은 대상으로 적용
  //   lane: 자차 차로 전방(lane_blocked), arc: 원호 추종 중이면 추종 경로 전방(path_blocked)도 포함
  bool target_blocked(const PlanContext& c, bool arc) const;
  const DriveConfig& c_; CorridorPath gen_; bool done_ = false;
  Polyline target_w_;   // (R3.1g) 매칭 장애물 점 기억 (새 카메라 프레임이 없어도 유지, 미션 종료·확인 만료 시 삭제)
  double obs_odo_ = kNaN, obs_t_ = -1e18, block_t_ = -1e18;
  double exit_odo_ = -1e18;   // (R3.1) 추종 경로 막힘으로만 진입한 경우: 진입 시 막힘 위치에 도달하기 전에는 회피 종료 금지
  mutable double arc_block_t_ = -1e18;   // (R3.1b) 원호 추종 중 막힘(확인됨) 마지막 관측 시각: 막힘 판정 깜빡임에도 감속 유지 (obstacle_mem_s)
  mutable double probe_t_ = kNaN; mutable bool probe_ok_ = false; mutable std::string probe_reason_;   // (R3.1) 추종 경로 막힘 시 회피 경로 사전 계획 결과 (같은 주기 기록용)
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
  std::optional<ActivePath> propose(const PlanContext&, const MissionPlan&, PlanTelemetry&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override { return gen_.ok && cur.world.size() > 1; }
  bool verify(const PlanContext& c, const MissionPlan&, const Polyline& l) const override { return gen_.verify(c, l); }
  bool blend_ok(const PlanContext&, const MissionPlan&, const ActivePath&) const override { return true; }
  int lock() const override { return 1; }
 private:
  const DriveConfig& c_; CorridorPath gen_;
  ConeTracker cones_; double scan_stamp_ = kNaN; std::vector<std::pair<double, Vec2>> auth_;   // 인식 (유지)
  std::optional<std::pair<Pose2, double>> prior_;   // 통로 중앙선 (world 점+방향, 폭)
  bool corridor_ = false, exit_ = false; int passed0_ = 0; double clear_odo_ = kNaN, odo0_ = 0, block_ = -1e18;
};

class BranchMission : public PathMission {   // 갈림길: V(갈림) 판단과 A/B 방향 판단 분리 -> 둘 다 확정되면 선택 방향 외곽선 안쪽 offset 추종 (R3.1e)
 public:
  explicit BranchMission(const DriveConfig& c);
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
  std::optional<ActivePath> propose(const PlanContext&, const MissionPlan&, PlanTelemetry&) override;
  bool keep(const PlanContext&, const MissionPlan&, ActivePath& cur) const override;
 private:
  void forget_fork() { fork_n_ = 0; apex_odo_ = kNaN; }
  int side() const { return choice_ ? (((choice_ == 'A') == c_.mission.branch_a_left) ? 1 : -1) : 0; }
  // (R3.1e) 외곽선 (현재 차량좌표): 진입 후 = 추적 중인 외곽선(outer_w_), 진입 전 = 선택 방향 가장 바깥 노란선(근거리 끝점 기준)
  std::optional<Polyline> outer_now(const PlanContext& c) const;
  // 기준선(현재 차량좌표)에 기존 경로를 hermite_bridge 로 연결. pts 가 있으면 충돌 검사(path_blocked) 통과 경로 우선, 막힌 지점 s_first
  std::optional<Polyline> connect_path(const PlanContext& c, Polyline ref, const Polyline* pts, double* s_first) const;
  // (R3.1e) 분기 경로 = 외곽선 안쪽 차로폭/2 offset + 연결. propose 와 진입 전 검사가 같은 생성을 사용. 섬(V) 경계선은 사용 안 함
  std::optional<Polyline> branch_path(const PlanContext& c, const Polyline* pts, double* s_first = nullptr) const;
  // (R3.1d B안) 진입 전 생성한 분기 경로를 기준으로 기존 충돌 검사(path_blocked, blocked_ahead/blocked_half) - 매 주기 재계산
  bool branch_clear(const PlanContext& c, double* s_first = nullptr) const;
  const DriveConfig& c_; std::string phase_ = "committed";
  // 방향 판단 (A/B 표지판만, 기본 방향 없음)
  char choice_ = 0; std::string choice_why_;
  // V 판단 (V 관측 + 거부: 점선쌍 3차로 / 카메라 장애물 장면 / 카메라-LiDAR 장애물 매칭). (R3.1d) 차로 막힘은 V 거부가 아니라 분기 경로 충돌 검사로 판단
  int fork_n_ = 0; double apex_odo_ = kNaN; std::string veto_; double veto_t_ = -1e18, veto_odo_ = 0;
  double rejected_apex_ = kNaN;   // 거부된 V 꼭짓점(odo): 같은 꼭짓점(±.30 m)은 통과할 때까지 다시 V 로 해석하지 않음
  bool rejected_cam_ = false;     // (R3.1d) 그 거부가 카메라 장애물 장면·매칭 근거 -> A/B 방향 확정 시 해제
  double cool_ = -1e18, exit_odo_ = 0; bool exit_ = false;
  // (R3.1e) 외곽선 추적(world) / 역 V 연속 관측 수·관측 이력 / 종료 조건 동시 만족 시작 시각
  Polyline outer_w_; bool outer_new_ = false; int rv_n_ = 0; bool rv_seen_ = false; double ok_t0_ = kNaN;
  // (R3.1f) 종료 연결 경로(world, 외곽선 offset 경로 -> 전방 차선쌍 중앙) / 이번 프레임 갱신 / 기본 주행 인계 가능(차량 근처 정상 차선쌍)
  Polyline exit_w_; bool exit_new_ = false, handover_ = false;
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
  explicit MissionManager(const DriveConfig& c);
  void reset();                                         // 재출발: 모든 미션 판단 상태 초기화 (인식 추적 유지)
  void perceive(const PlanContext& c, PlanTelemetry& tel);   // 매 주기 (허가 무관)
  MissionPlan update(const PlanContext& c, PlanTelemetry& tel);   // 주행 허가 중에만
  PathMission* provider(PathRequest r);                 // 이 경로 요청을 담당하는 미션 (Parking/None: nullptr)
 private:
  void apply_start_state();
  void sense_obstacles(const PlanContext& c);   // 새 표지판 프레임: 카메라 장애물 장면 + 카메라-LiDAR 매칭 -> MissionBoard
  void switch_to(PathMission* m, const PlanContext& c, const std::string& why, bool call_enter = true);
  const DriveConfig& c_; MissionBoard board_;
  LaneFollowMission lane_; ObstacleMission obstacle_; ConeMission cones_; BranchMission branch_; ParkingMission parking_; DoneMission done_;
  SlowZoneMission slow_; StopLineMission stop_;
  PathMission* active_ = nullptr;
};
}  // namespace tt02
