// (R4.1) 도로 모델: 경계 증거 지도(BoundaryMap) + 매 계획 주기 주행 가능 격자(DrivableMask) + 차로 슬롯(LaneSlots).
//   기억은 벡터 경계선만 유지한다. 격자는 계획 1주기 동안만 쓰고 버린다. 안전 판정(격자)은 차로 구성과 무관하다.
//   수치 [가정]: 실측 전 설계값. 실차·Jetson 미검증.
#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include "tt02_core/common.hpp"
#include "tt02_core/vehicle.hpp"

namespace tt02 {
struct LaneFrame;

enum class Coverage { Inside, Outside, Unknown };

// 계획 시점 차량좌표 경계선. 'Y' 노란 실선 = 넘을 수 없는 실측 경계, 'D' 흰 점선 = 넘을 수 있는 차로 구분선
struct BoundaryLine {
  char kind = 'Y';
  Polyline xy;
  std::vector<double> sigma;  // 점별 위치 불확실도 [m]
  bool remembered = false;    // 최신 차선 프레임에서 관측되지 않은 점 포함
};

struct BoundaryConfig {   // [가정]
  double sigma0 = .01;     // 최신 BEV 관측 불확실도 [m]
  double per_m = .02;      // 주행거리당 증가 [m/m] (엔코더 거리 오차)
  double per_rad = .05;    // 방위 변화 [rad] x 차량-점 거리 [m] 당 증가 (조향 기반 방위 오차 5%)
  double sigma_max = .04;  // 초과 점은 사용하지 않음 (도로 축소 상한: 허용 겹침 3 cm 까지만 줄임)
  double match = .04;      // 같은 선 판정: 겹침 횡차 중앙값 상한 [m]
  double max_age = 1.2;    // 마지막 관측 후 유지 시간 [s] (= road_max_age, 일시 오검출 제거)
  double reg_shift = .05, reg_turn = .05;  // 재정합 허용 최대 이동 [m]·회전 [rad]
};

// 경계 증거 지도: 노란선·흰 점선을 world 좌표에서 선 단위로 추적. 점마다 관측 시각·주행거리·방위·기준 불확실도.
//   새 프레임과 겹치는 모든 선(흰 점선 포함)으로 강체 재정합 후 겹침 구간만 교체하고, 가려진 부분은 기억으로 유지
class BoundaryMap {
 public:
  struct Point { Vec2 w; double t, odo, yaw, sigma; };  // sigma: (odo, yaw) 시점 기준 불확실도
  struct Track { char kind = 'Y'; std::vector<Point> pts; };
  void update(const LaneFrame& f, const BoundaryConfig& c);
  std::vector<BoundaryLine> snapshot(const Pose2& now, double odo, double t, const BoundaryConfig& c) const;
  void clear() { tracks_.clear(); pending_yellow_.clear(); last_stamp_ = -kInf; }
  const std::vector<Track>& tracks() const { return tracks_; }
  // 직전 재정합 (진단): 사용 쌍 수, 이동 [m], 회전 [rad], 적용 여부
  int reg_pairs = 0; double reg_dx = 0, reg_dy = 0, reg_th = 0; bool reg_used = false;
  static double sigma_at(const Point& p, const Pose2& now, double odo, const BoundaryConfig& c);

 private:
  std::vector<Track> tracks_;
  std::vector<Track> pending_yellow_;  // same-position dash->yellow needs two distinct consecutive frames
  double last_stamp_ = -kInf;
};

struct MaskConfig {   // [가정]
  double res = .02, x0 = -.60, x1 = 3.10, y0 = -1.80, y1 = 1.80;  // 격자 [m]: 탐색 범위 2.6 m + 차체
  double lane_width = .52;
  double support = .52;     // 관측선 지지 폭: 도로 위 모든 점은 어떤 도색선에서 한 차로 폭 안 (트랙 구조)
  double blind_x = .45;     // 카메라 근거리 사각 (BEV 시작)
  double near_gap = .20;    // [가정] BEV 시작~차선 근접 끝단 최대 간격 (근접 끝단 반원 지원 적용 범위)
  double blind_margin = .05;  // 사각지대 연결 폭: 차체 측면 바깥 [m]
  double sigma0 = .01;
};

// 계획 1주기 주행 가능 격자 (차량좌표). Inside = 현재 차체에서 실측·추정 경계를 넘지 않고 이어지는 관측 지지 영역,
//   Outside = 노란선과 그 바깥(도로 반대편) 및 추정 경계, Unknown = 미관측. 격자 근처 경계는 정밀 XY 검사로 판정
class DrivableMask {
 public:
  struct Barrier { Vec2 a, b; double excess = 0; bool inferred = false; };  // excess = sigma - sigma0 (노란선)
  static std::shared_ptr<const DrivableMask> build(const std::vector<BoundaryLine>& lines, const Footprint& fp,
                                                   const MaskConfig& c);
  // 차체 판정. inset: 실측 노란선 허용 겹침 [m] (탐색 0, 검증 line_in). 추정 경계는 겹침 0
  Coverage check(const Pose2& p, const Footprint& fp, double inset) const;
  // 실측 노란선만 정밀 검사 (미션 통로의 도색 제약용)
  bool paint(const Pose2& p, const Footprint& fp, double inset) const { return hits(p, fp, inset, true); }
  // Ordinary lane tracking: body/tyre contact with paint is not a stop.
  // Only rear-axle departure into a measured exterior strip is a stop.
  bool axle_outside(const Pose2& p) const;
  Coverage cell(Vec2 q) const;
  double barrier_distance(Vec2 q) const;
  const std::vector<Barrier>& barriers() const { return bars_; }
  const MaskConfig& config() const { return c_; }
  double build_ms = 0;
  int n_inside = 0;

 private:
  MaskConfig c_;
  int nx_ = 0, ny_ = 0;
  std::vector<uint8_t> label_;  // 0 Unknown, 1 Inside, 2 Outside, 3 measured outside strip
  std::vector<float> bd_;       // 장벽(노란선·추정 경계) 셀까지 거리 [m]
  std::vector<Barrier> bars_;
  std::vector<std::vector<int>> buckets_;  // 장벽 선분 공간 색인 (.20 m)
  int bx_ = 0, by_ = 0;
  bool hits(const Pose2& p, const Footprint& fp, double inset, bool measured_only) const;
  int index(Vec2 q) const;
};

// Track-specific cross sections: measured adjacent paint types, not a
// vehicle-wide lane count. Roles are valid locally; Left/Middle/Right
// correspond to 1/2/3 in the three-lane section. Inferred bands are Unknown.
// These are guide/cost evidence ONLY, never collision/road-exit permission.
enum class LaneRole { Unknown, Single, Left, Middle, Right };
struct TrackLane { double right, left; LaneRole role; };
struct TrackSection { double s; std::vector<TrackLane> lanes; };
struct TrackLayout {
  Vec2 forward{1., 0.};
  std::vector<TrackSection> sections;
  bool usable() const { return !sections.empty(); }
  double lane_error(Vec2 q) const;
};
TrackLayout track_layout(const std::vector<BoundaryLine>& lines, double width);

// 차로 슬롯: 관측선(노란선·흰 점선, 기억 포함)의 중심선 기준 횡위치로 차로 중심을 계산. 경로 유도·비용 전용 (안전 판정 아님)
//   선 사이 간격이 차로 n 개면 n 등분, 바깥 흰 점선 너머 한 차로. dl/dr: 바깥 슬롯 + 차로 반폭
std::vector<double> lane_slots(const Polyline& center, const std::vector<BoundaryLine>& lines, double w,
                               double* dl = nullptr, double* dr = nullptr);
}  // namespace tt02
