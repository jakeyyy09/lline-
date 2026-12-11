// (R3.1c) 카메라 obstacle 추적 -> LiDAR 미관측 장애물 가상 점유 (막힘 판정·회피 계획 전용, 안전 제어(SafetySupervisor)는 LiDAR만 사용)
// 실차 run80_20261211_223520: 낮은 상자를 카메라는 약 2 m 앞에서 연속 검출했으나 LiDAR는 0.92 m에서 처음 관측 -> 회피 불가 정지.
// - 연속 검출(min_hits, 간격 hit_gap_s 이내)된 obstacle 만 확정. 위치는 world(오도메트리) 좌표로 기억
// - 위치오차 = err0 + err_k * 거리 [가정] -> 가상 점유 원 반경에 더함 (원거리일수록 보수적)
// - 추정 영역 안에 중심이 있는 LiDAR 군집이 있으면 같은 장애물: 위치를 LiDAR 실측으로 갱신, 가상 점 생성 안 함 (중복 방지, LiDAR 점이 대신 점유)
// - 마지막 관측(카메라·LiDAR) 후 mem_s 경과 또는 후륜축 뒤로 지나가면 삭제
#pragma once
#include <vector>
#include "tt02_core/avoid.hpp"
#include "tt02_core/common.hpp"
#include "tt02_core/mission.hpp"
#include "tt02_core/vehicle.hpp"

namespace tt02 {
struct CamObsConfig {             // 모두 [가정, 실차 미검증] — params cam_obs_*
  bool enable = true;
  double conf = .50;              // obstacle 최소 신뢰도
  double x_min = .30, x_max = 3.0, y_max = 1.2;   // 사용 범위 (촬영 시각 차량좌표) [m]
  double gate = .25;              // 같은 장애물 연결 거리 (+ 위치오차/2) [m]
  int min_hits = 3;               // 연속 검출 횟수 (확정)
  double hit_gap_s = .50;         // 연속으로 보는 검출 간격 상한 [s]
  double mem_s = 1.0;             // 마지막 관측 후 유지 [s]
  double half_w = .15, depth = .30;   // 가상 장애물 반폭·깊이 [m]
  double err0 = .05, err_k = .06;     // 위치오차 [m] = err0 + err_k * 거리
  double plan_err_ratio = .5;     // 회피 계획 점유 반경에 더하는 위치오차 비율 (막힘 판정은 1.0). 나머지는 계획기 soft 여유(비용)가 담당
  double lidar_r = .20;           // 추정 영역 바깥 이 거리 안 LiDAR 점 = 같은 장애물 [m]
  double lidar_hold_s = .30;      // LiDAR 관측 후 이 시간 동안 가상 점 생성 안 함 [s]
};
struct CamObsTrack {
  Vec2 w{0, 0};                   // 장애물 앞면(차량 쪽) 추정 위치 (world)
  double err = 0; int hits = 0;
  double last_cam = -1e18, last_lidar = -1e18;
};
class CamObstacleTracker {
 public:
  CamObsConfig cfg; Footprint fp; double link = .10;   // link: LiDAR 군집 분할 간격 [m] (DriveConfig.cone.link 공용)
  void reset() { tr_.clear(); }
  // dets: 촬영 시각 차량좌표 검출, cam_pose: 촬영 시각 자세, t: 촬영 시각
  void observe(const std::vector<Detection>& dets, const Pose2& cam_pose, double t);
  // pts: 현재 차량좌표 LiDAR 점. LiDAR 갱신·만료 후 확정·LiDAR 미관측 장애물의 가상 점을 out 에 추가. 반환: 가상 장애물 수
  // road: 현재 도로 모델 (있으면 추정 중심이 주행 가능 경계 밖인 장애물은 가상 점 생성 안 함 — 근접 시 LiDAR 가 판단)
  // out_block: 막힘 판정용 (공칭 + 위치오차 전체), out_plan: 회피 계획용 (공칭 + plan_err_ratio * 위치오차)
  int update(const Pose2& P, double t, const Polyline& pts, Polyline* out_block, Polyline* out_plan, const RoadFrame* road = nullptr);
  const std::vector<CamObsTrack>& tracks() const { return tr_; }
 private:
  std::vector<CamObsTrack> tr_;
};
}  // namespace tt02
