// BEV 투영 (Run78A geometry.py BevProjector / load_bev_calibration / set_bev_range 이식) + V자 갈림길 검출(branch_logic.find_fork).
// 캘리브레이션: 설치 시 오프라인 변환기(tools/install/bev_npz_to_yaml.py)가 npz -> yml + valid_mask.png 생성. 값 변경 없음.
#pragma once
#include <optional>
#include <string>
#include <opencv2/core.hpp>
#include "tt02_core/lane.hpp"

namespace tt02 {
struct BevCalib {
  cv::Mat K, D, newK, H;          // CV_64F
  double x_min = 0, x_max = 0, y_min = 0, y_max = 0, ppm = 0; int width = 0, height = 0;
  cv::Mat valid;                  // CV_8U 0/255 (보정 BEV 크기)
  bool load(const std::string& yml_path, std::string* err = nullptr);
};

class BevProjector {
 public:
  // x_max_override > 0 이면 set_bev_range(x_max) 와 동일 (보정 범위 밖은 거부)
  // full_fov: 보정 valid mask(측방 약 ±30°)에 원본 영상이 실제로 덮는 지면 영역(가장자리 margin_px 제외)을 더함.
  //   (R4.2b) 오른쪽·왼쪽 바깥 점선이 원본 영상에 있으나 BEV 에서 지워지던 원인 수정.
  bool init(const BevCalib& c, double x_max_override, std::string* err = nullptr, bool full_fov = false, int margin_px = 4);
  void warp(const cv::Mat& bgr, cv::Mat& out) const;      // INTER_LINEAR, BORDER_CONSTANT 0
  bool image_px_to_vehicle(double u, double v, double& x, double& y) const;
  BevGeometry geometry() const { return geo_; }
  const cv::Mat& valid_mask() const { return valid_; }
  const cv::Mat& map_x() const { return mx_; }
  const cv::Mat& map_y() const { return my_; }
  int width() const { return w_; }
  int height() const { return h_; }
 private:
  BevCalib c_; BevGeometry geo_; cv::Mat mx_, my_, valid_, Hinv_; double v_shift_ = 0; int w_ = 0, h_ = 0;
};

struct ForkObs { Vec2 apex; Polyline left_arm, right_arm; };
std::optional<ForkObs> find_fork(const cv::Mat& ymask, const BevGeometry& g, int min_area_px = 150, double max_apex_y = .25,
                                 double min_spread = .08, int sub = 2);
}  // namespace tt02
