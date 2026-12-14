// Run80 통과공간(free-corridor) 회피 계획기 — Run78A lattice(local58, 차로 목표 고정 후보 65개) 대체.
// 도로 중심선 기준 (s,d) 좌표에서 점유(LiDAR+카메라 점)를 차체 footprint 로 팽창 ->
// 횡위치 격자 동적계획(상태 = 횡위치 d, 기울기 dd/ds)으로 곡률·기울기 한계 안에서 최소비용 경로 선택.
// - 차로 경계가 아닌 실제 빈 공간을 통과 (두 장애물 사이 틈 포함), 여러 장애물 동시 고려
// - 종단 2구간 기울기 0 강제 -> 회피 후 도로와 평행 정렬
// - 이전 경로 횡위치에 비용 -> 불필요한 재생성/진동 방지
// - 최종 경로는 실제 추종 법칙 rollout + footprint 점유 검사로 검증, 실패 시 경로 없음(정지)
#pragma once
#include <string>
#include <vector>
#include "tt02_core/tracking.hpp"

namespace tt02 {
struct RoadFrame {                 // 계획 시점 차량좌표
  Polyline center;                 // 기준 차로 중심선 (차량 뒤 ~ 앞 2.5 m 이상)
  std::vector<double> lanes;       // 차로 중심 횡위치 (center 기준, +좌)
  double d_left = .26, d_right = -.26;   // 주행 가능 경계 (차선 도색 위치)
  double lane_width = .52;
  int edge_left = -1, edge_right = -1;   // (R3.1h) 경계 근거: 1 노란선 관측, 0 흰 점선 관측(너머 차로), -1 미관측
  double goal = kNaN;              // (R3.1h) 목표 차로 중심 횡위치 (NaN: 목표 없음). w_stay 기준 + 종단 목표 영역(차로 안 차체 통과 범위)
  bool goal_hard = false;          // (R3.1h) 종단이 목표 영역 안인 경로만 허용 (확인된 섬이 있을 때: 반대 방향 진입 금지)
};

struct AvoidConfig {
  double horizon = 2.6, ds = .20, dd = .015;
  double max_slope = .80;          // |dd/ds| (≈38.7°). (R3.1j) .50 -> .80: 좁은 엇갈림 배치의 "크게 비켜 지난 뒤 되돌림" 경로 탐색 (실차 234411)
  int max_dslope_cells = 3;        // 구간당 기울기 변화 (DP 곡률 ≤ 3*dd/ds^2 = 1.125 1/m). (R3.1j) 2 -> 3.
                                   //   DP 는 후보 형상 제한일 뿐: 실제 최대 조향(곡률 ~1.0 1/m)·조향 변화율은 검증 rollout(SteerModel) 이 최종 판정
  double margin = .05;             // 차체 외곽(half/front/rear)은 CorridorPlanner::fp (DriveConfig.fp 단일 출처)
  double edge_margin = .02;        // 차체 측면 ~ 도로 경계선 여유
  double soft = .12;               // 추가 여유(비용)
  double w_lane = 4, w_stay = .6, w_soft = 60, w_prev = 3, w_slope = .4, w_curv = .8, w_end = 10;
  double w_goal = 200;             // (R3.1h) [가정] 종단 2구간 목표 영역 이탈 비용 (목표 있을 때만)
  double tail = .40;               // 종단 직선 연장
  double alt_lead = .15;           // (R3.1j) [가정] 대체 후보: 최적 경로 검증 충돌 탈락 시 DP 점유 검사 차체 앞·뒤 연장 [m] (0: 대체 후보 없음)
  // CorridorPath 기존 경로 우선 유지 판정 [가정]
  double keep_ahead = 1.4;         // 남은 경로가 이 이상이면 유지 후보 [m] (미만이면 재계획)
  double keep_clear = .10;         // 유지 경로의 최신 스캔 최소 이격 하한 [m] (미만이면 즉시 재계획)
  double keep_end_tol = .12;       // 경로 끝과 가장 가까운 차로 중심 횡차 상한 [m]
  int keep_noise_n = 2;            // 도로 경계·끝 정렬 위반이 연속 차선 프레임 수 이상일 때만 재계획 (차선 잡음 억제)
};

struct AvoidPlan {
  bool ok = false; std::string reason;
  Polyline path;                   // 계획 시점 차량좌표
  std::vector<double> s, d;        // 도로좌표 결정점
  double cost = 0, min_clear = 0;
  bool alt = false;                // (R3.1j) 대체 후보(alt_lead 재탐색)로 얻은 경로
  int lane = 0;                    // 종단 차로 index (lanes 기준)
  // (R3.1h) 목표 상태: 0 목표 없음, 1 선택 경로 종단이 목표 영역, 2 목표 영역 종단 경로가 있으나 비용상 미선택,
  //   3 계획 거리 안에서 목표 영역 종단 경로 없음 (DP 표의 실제 주행 가능 경로 유무로 판정, 고정 거리 가정 없음)
  int goal_state = 0;
};

class CorridorPlanner {
 public:
  AvoidConfig cfg; Footprint fp; SteerModel sm;
  // pts: 장애물 점(계획 시점 차량좌표). prev_d: 이전 계획을 현재 도로좌표로 옮긴 (s,d) (없으면 빈 벡터)
  AvoidPlan plan(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                 const std::vector<Vec2>& prev_sd) const;
  // 현재 차로 전방 점유 여부 (회피 필요 판단)
  // DP 1회 (lead: DP 점유 검사 차체 앞·뒤 연장, 대체 후보 전용) + 검증
  AvoidPlan plan_dp(const RoadFrame& road, const Polyline& pts, double k0, double speed, const std::vector<Vec2>& prev_sd, double lead) const;
  static bool lane_blocked(const RoadFrame& road, const Polyline& pts, double lane_d, double s_ahead, double half_w,
                           double* s_first = nullptr);
  // 경로 검증: 실제 추종 rollout + 점유(차체 영역) + 도로 경계 (road.center 가 없으면 도로 경계 검사 생략: 갈림길 경로)
  //   lines: (R3.1h) 섬 경계 노란선 기억 = 도로 경계선 -> 아래 도로 경계 검사와 같은 허용(차체 외곽 edge_margin+.01 까지). pts(물체)는 기존 여유(cfg.margin) 그대로
  bool verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed, double dist,
              double* min_clear, std::string* why, const Polyline* lines = nullptr) const;
  // (R3.1h) 공통 제약 차체 영역 자유 거리: 물체 점 = margin, 경계선 점(lines) = 차체 외곽을 line_in 만큼 줄인 영역 접촉 금지 (도로 경계 검사와 같은 허용)
  static double cons_free(const std::vector<Pose2>& poses, const Polyline& obs, const Polyline* lines, const Footprint& fp, double margin, double line_in);
  double line_in() const { return cfg.edge_margin + .01; }
};
}  // namespace tt02
