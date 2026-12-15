// 차선 마스크 -> 경계선·주행경로 (Run78A lane_logic.py LanePathExtractor 의 C++ 이식).
// 판단 규칙·임계값은 원본과 동일하게 유지. 결과 비교는 test/test_lane_regression.
#pragma once
#include <opencv2/core.hpp>
#include <string>
#include "tt02_core/common.hpp"

namespace tt02 {
struct BevGeometry {
  double x_min = .45, x_max = 1.80, y_max = 1.03, px_per_m = 500.; int w = 1031, h = 676;
  Vec2 px_to_vehicle(double u, double v) const { return {x_max - v / px_per_m, y_max - u / px_per_m}; }
  Vec2 vehicle_to_px(double x, double y) const { return {(y_max - y) * px_per_m, (x_max - x) * px_per_m}; }
};

struct LaneLine {
  Polyline xy;     // 사용 형상 (지그재그는 직선화)
  Polyline raw;    // 원래 형상 (지그재그 아님이면 xy 와 동일)
  bool zig = false;
  const Polyline& kxy() const { return zig ? raw : xy; }
};

struct ObservedLine { char kind = 'D'; Polyline xy; };  // 'Y' 노란 실선 / 'D' 흰 점선
// 흰 점선 조각 연결 (한 선이 여러 조각으로 인식되어도 같은 선). road_model.cpp
std::vector<ObservedLine> join_dashes(std::vector<ObservedLine> obs);

struct LaneParams {
  double lane_width = .52; int row_step = 10, min_points = 4; bool inner_follow = true;
  double corner_deg = 15., max_line_m = .08; int min_area_px = 120;
  double min_line_m = .10, link_m = .08, step_m = .02, outer_offset_m = .40; int corner_hold = 15;
  double ff_r_min = .5, ff_r_max = 1.5, ff_x_max = 1.05, zig_min_m = .40, zig_wiggle_m = .02, zig_win_m = .30;
  double dash_gap_m = .30, dash_deg = 20., dash_lat_m = .05, ff_min_len_m = .4, inner_offset_m = .25;
  double outer_corner_offset_m = .30;
};

// 차선 추출 결과 (한 프레임)
struct LaneResult {
  Polyline path;            // 주행 경로 (차량좌표, 촬영 시점)
  std::string info;         // C/L/R/inL/inR/Li/Ri/inner_lost/reject_shape
  bool has_left = false, has_right = false;
  LaneLine left, right;
  std::vector<ObservedLine> observed;
  int cdir = 0; std::string phase = "straight";
  double curv_ff = 0, curv_ahead = 0, legacy_curve = 0, legacy_x = -1, corner_turn = 0;
  bool multi_lane = false; int n_zig = 0, n_dash = 0;
  Polyline road_reference;  // 명목 차로 중앙 (점선 포함 시)
};

class TurnEvidence {
 public:
  void reset() { direction = 0; n = 0; stamp = -kInf; }
  int update(int d, double t) {
    if (t <= stamp) return 0;
    if (t - stamp > .65) { n = 0; direction = 0; }
    stamp = t; n = (d && d == direction) ? n + 1 : int(bool(d)); direction = d;
    return n >= 2 ? d : 0;
  }
  int direction = 0, n = 0; double stamp = -kInf;
};

class LaneExtractor {
 public:
  LaneExtractor(const LaneParams& p, const BevGeometry& g) : P(p), G(g) {}
  // mode: "center" | "left" | "right". instances: 인스턴스별 BEV 마스크(0/255). ymask: 노란선 마스크.
  LaneResult extract(const std::vector<cv::Mat>& instances, const cv::Mat& ymask, const std::string& mode, double now,
                     bool geometry_only);
  bool force_exit(int direction, int suppress_frames);
  void reset_tracking() { prev_[0].valid = prev_[1].valid = false; }
  double lane_width() const { return P.lane_width; }
  const LaneParams P; const BevGeometry G;

  // 내부 단계 (테스트용 공개)
  std::vector<LaneLine> lines(const std::vector<cv::Mat>& instances, bool clean);
  int yellow(const Polyline& poly) const;  // 1 노랑, 0 아님, -1 마스크 없음
 private:
  struct Prev { Polyline poly; int age = 0; bool valid = false; };
  std::vector<LaneLine> component_lines(const cv::Mat& mask, bool clean, int ox, int oy);
  std::vector<LaneLine> merge(std::vector<LaneLine> lines);
  int track_side(const Polyline& p) const;
  void pick(const std::vector<LaneLine>& lines, bool near_first, int& li, int& ri);
  Polyline offset(const Polyline& poly, int side, double dist, bool explicit_dist) const;
  void ff(const LaneLine& line, int d, double dr, LaneResult& r) const;
  double curv(const Polyline& line, int d, double dr) const;
  void corner_preview(const LaneLine* left, const LaneLine* right, bool enabled, double now, LaneResult& r);
  Polyline road_reference(const LaneLine* left, const LaneLine* right) const;
  cv::Mat ymask_; int n_zig_ = 0, n_dash_ = 0;
  Prev prev_[2];  // [0]=left(+1), [1]=right(-1)
  int cdir_ = 0, chold_ = 0, clear_frames_ = 0, suppress_n_ = 0, suppress_dir_ = 0;
  std::string phase_ = "straight";
  TurnEvidence turn69_;
};

// 공용 기하 함수 (원본과 동일)
Polyline lane_resample(const Polyline& poly, double step);  // 등간격 + 3점 평활
// 국부 2차 회귀 평활 (호길이 ±half 창, step 등간격): 곡률을 줄이지 않고 점 잡음만 제거 (계획 기준선용)
Polyline smooth_path(const Polyline& poly, double step = .05, double half = .20);
// Return only a repaired, validated guidance curve. Never change the measured line.
Polyline unfold_offset(const Polyline& boundary, double signed_distance);
Polyline clean_path_prefix(const Polyline& poly);           // r62_prefix
bool usable_path(const Polyline& p, double min_radius, size_t min_points);
std::vector<double> path_curvatures(const Polyline& p);
double heading_change(const Polyline& poly, double min_len = .15);
double bend69(const Polyline& edge);
int inside_turn69(const Polyline* left, const Polyline* right);
bool aligned_pair69(const Polyline& left, const Polyline& right);

// 마스크 후처리
cv::Mat raster_lane_mask(const cv::Mat& letterboxed, int h, int w);  // 레터박스 역변환 + 0/255
// 관측 통로 내 정지선 (detect_stop_line60). 없으면 NaN.
double detect_stop_line(const cv::Mat& gray, const Polyline* left, const Polyline* right, const cv::Mat& valid,
                        const BevGeometry& g, double lane_width, int white_thresh = 170, double band_m = .20,
                        double min_fill = .7, int min_rows = 3, double max_thick_m = .10);
}  // namespace tt02
