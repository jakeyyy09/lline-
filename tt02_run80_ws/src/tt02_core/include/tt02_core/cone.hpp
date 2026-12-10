// Run80 라바콘 인식 (Run78A cone_logic.py cluster/authorized_cones52/ConeTracker + route57.cone_geometry57 이식).
// - 군집: 스캔 순서 이웃 점 간격 < link -> 한 물체. 폭 cone_w, 점 수 min_pts 이상이 콘 후보
// - 신규 트랙은 카메라 cone(신뢰도 >= 0.5) 지면점과 1:1 매칭된 군집만 생성 (원본 authorized_cones52)
// - 추적: 원본은 엔코더+곡률 예측, Run80 은 스캔 시각 자세(world)로 고정 -> 같은 의미, 누적오차 없음
// - 통로 기하: 두 줄 적합(회전각 -50~50°, 폭 0.32~1.20 m), 한 줄만 보이면 직전 두 줄 폭으로만 보정(폭 창작 금지)
#pragma once
#include <optional>
#include <vector>
#include "tt02_core/common.hpp"

namespace tt02 {
struct ConeCluster { Vec2 c; double w = 0; int n = 0; };
std::vector<ConeCluster> cluster_scan(const Polyline& pts, double link, int min_pts = 1);

struct ConeConfig {
  double w_min = .02, w_max = .25; int min_pts = 2;            // cone_w_min/max, cone_min_pts
  double link = .06, gate = .15; int confirm = 2, max_miss = 15;
  double auth_conf = .50, auth_dx = .24, auth_dy = .20, auth_age = .55;
  double clear_m = .5;                                         // cone_clear_m: 마지막 콘 이후 이 거리 -> 완료
};

struct ConeGeometry {                // 현재 차량좌표 통로 중앙선: 방향 heading, 법선 방향 횡위치 mid, 폭 width
  double heading = 0, mid = 0, width = .6; bool single_row = false;
};
// cones: 확정 콘 (차량좌표). interior: 통로 안(진입 후). prior: 직전 기하 (현재 차량좌표로 변환된 값)
std::optional<ConeGeometry> cone_geometry(const Polyline& cones, bool interior, const ConeGeometry* prior);

class ConeTracker {
 public:
  ConeConfig cfg;
  void reset() { tracks_.clear(); passed_ = 0; seen_ = false; }
  // clusters: 스캔 시각 차량좌표, scan_pose: 그 시각 world 자세, auth_world: 최근 카메라 cone 지면점(world)
  void update(const std::vector<ConeCluster>& clusters, const Pose2& scan_pose, const std::vector<Vec2>& auth_world,
              const Pose2& now_pose, double rear);
  Polyline confirmed_local(const Pose2& now_pose, double x_min = -1e9, double x_max = 1e9) const;
  int passed() const { return passed_; }
  bool seen_any() const { return seen_; }
 private:
  struct Track { Vec2 w; int hits = 1, miss = 0; };
  std::vector<Track> tracks_; int passed_ = 0; bool seen_ = false;
};
}  // namespace tt02
