#include "tt02_core/bev.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace tt02 {
bool BevCalib::load(const std::string& path, std::string* err) {
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) { if (err) *err = "cannot open " + path; return false; }
  fs["K"] >> K; fs["D"] >> D; fs["new_K"] >> newK; fs["H_bev"] >> H;
  fs["x_min"] >> x_min; fs["x_max"] >> x_max; fs["y_min"] >> y_min; fs["y_max"] >> y_max; fs["px_per_m"] >> ppm;
  fs["bev_width"] >> width; fs["bev_height"] >> height;
  std::string mask_file; fs["valid_mask_file"] >> mask_file;
  int iw = 0, ih = 0; fs["image_width"] >> iw; fs["image_height"] >> ih;
  if (iw != 1280 || ih != 720) { if (err) *err = "image size must be 1280x720"; return false; }
  if (K.empty() || D.empty() || newK.empty() || H.rows != 3 || H.cols != 3) { if (err) *err = "missing matrices"; return false; }
  K.convertTo(K, CV_64F); D.convertTo(D, CV_64F); newK.convertTo(newK, CV_64F); H.convertTo(H, CV_64F);
  if (std::abs(ppm - 500.) > 1e-9) { if (err) *err = "px_per_m != 500"; return false; }
  std::string dir = path.substr(0, path.find_last_of('/') + 1);
  cv::Mat m = cv::imread(mask_file.empty() ? "" : (mask_file[0] == '/' ? mask_file : dir + mask_file), cv::IMREAD_GRAYSCALE);
  if (m.empty() || m.rows != height || m.cols != width) { if (err) *err = "valid mask missing/size mismatch"; return false; }
  valid = (m > 0); valid.convertTo(valid, CV_8U, 1.);   // 0/255
  if (cv::countNonZero(valid) == 0) { if (err) *err = "empty valid mask"; return false; }
  return true;
}

bool BevProjector::init(const BevCalib& c, double x_max_override, std::string* err, bool full_fov, int margin_px) {
  c_ = c; double x_cal = c.x_max, x_max = c.x_max; int bh = c.height;
  if (x_max_override > 0) {   // set_bev_range
    if (x_max_override <= c.x_min || x_max_override > x_cal + 1e-9) { if (err) *err = "BEV range outside calibration"; return false; }
    x_max = x_max_override; bh = int(std::lround((x_max - c.x_min) * c.ppm)) + 1;
  }
  w_ = c.width; h_ = bh; v_shift_ = (x_max - x_cal) * c.ppm;
  geo_.x_min = c.x_min; geo_.x_max = x_max; geo_.y_max = c.y_max; geo_.px_per_m = c.ppm; geo_.w = w_; geo_.h = h_;
  Hinv_ = c.H.inv();
  // 맵 생성 (_build_map 과 동일 수식, float64 후 float32)
  std::vector<cv::Point3d> obj; obj.reserve(size_t(w_) * h_);
  const double* Hi = Hinv_.ptr<double>(); const double fx = c.newK.at<double>(0, 0), cx = c.newK.at<double>(0, 2), fy = c.newK.at<double>(1, 1), cy = c.newK.at<double>(1, 2);
  for (int v = 0; v < h_; ++v) for (int u = 0; u < w_; ++u) {
    double X = u, Y = v - v_shift_;
    double a = Hi[0] * X + Hi[1] * Y + Hi[2], b = Hi[3] * X + Hi[4] * Y + Hi[5], s = Hi[6] * X + Hi[7] * Y + Hi[8];
    obj.emplace_back(((a / s) - cx) / fx, ((b / s) - cy) / fy, 1.);
  }
  std::vector<cv::Point2d> raw;
  cv::projectPoints(obj, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), c.K, c.D, raw);
  mx_.create(h_, w_, CV_32F); my_.create(h_, w_, CV_32F);
  for (int v = 0, i = 0; v < h_; ++v) for (int u = 0; u < w_; ++u, ++i) { mx_.at<float>(v, u) = float(raw[i].x); my_.at<float>(v, u) = float(raw[i].y); }
  cv::Mat shift = (cv::Mat_<double>(2, 3) << 1, 0, 0, 0, 1, v_shift_);
  cv::warpAffine(c.valid, valid_, shift, cv::Size(w_, h_), cv::INTER_NEAREST, cv::BORDER_CONSTANT, 0);
  if (full_fov) {
    // Ground cells whose source pixel lies inside the raw image (not at its
    // edge): the camera does observe them. The distortion model is monotonic
    // over this range (1 + 3 k1 r^2 + 5 k2 r^4 > 0 checked below).
    const double k1 = c.D.at<double>(0), k2 = c.D.at<double>(1);
    const int W = 1280, Hh = 720;  // load() enforces the calibrated image size
    for (int v = 0, i = 0; v < h_; ++v) for (int u = 0; u < w_; ++u, ++i) {
      if (valid_.at<uint8_t>(v, u)) continue;
      const double r2 = obj[size_t(i)].x * obj[size_t(i)].x + obj[size_t(i)].y * obj[size_t(i)].y;
      if (1 + 3 * k1 * r2 + 5 * k2 * r2 * r2 <= 0) continue;
      const double X = u, Y = v - v_shift_, s = Hi[6] * X + Hi[7] * Y + Hi[8];
      if (s <= 0) continue;
      const auto& q = raw[size_t(i)];
      if (q.x >= margin_px && q.x <= W - 1 - margin_px && q.y >= margin_px && q.y <= Hh - 1 - margin_px) valid_.at<uint8_t>(v, u) = 255;
    }
  }
  mx_.setTo(-1, valid_ == 0); my_.setTo(-1, valid_ == 0);
  return true;
}

void BevProjector::warp(const cv::Mat& bgr, cv::Mat& out) const {
  cv::remap(bgr, out, mx_, my_, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
}

bool BevProjector::image_px_to_vehicle(double u, double v, double& x, double& y) const {
  std::vector<cv::Point2d> in{{u, v}}, und;
  cv::undistortPoints(in, und, c_.K, c_.D, cv::noArray(), c_.newK);
  const double* H = c_.H.ptr<double>(); double X = und[0].x, Y = und[0].y;
  double a = H[0] * X + H[1] * Y + H[2], b = H[3] * X + H[4] * Y + H[5], s = H[6] * X + H[7] * Y + H[8];
  double bu = a / s, bv = b / s + v_shift_;
  x = geo_.x_max - bv / geo_.px_per_m; y = geo_.y_max - bu / geo_.px_per_m;
  return std::isfinite(x) && std::isfinite(y);
}

// branch_logic._arm
static Polyline fork_arm(const Polyline& pts, Vec2 apex, double step = .03) {
  if (pts.size() < 2) return {};
  double mx = 0, my = 0; for (auto& p : pts) { mx += p.x - apex.x; my += p.y - apex.y; } mx /= pts.size(); my /= pts.size();
  double sxx = 0, sxy = 0, syy = 0; for (auto& p : pts) { double dx = p.x - apex.x - mx, dy = p.y - apex.y - my; sxx += dx * dx; sxy += dx * dy; syy += dy * dy; }
  double th = .5 * std::atan2(2 * sxy, sxx - syy); Vec2 ax{std::cos(th), std::sin(th)};   // 주축 (SVD vt[0] 와 동일 방향, 부호는 아래서 결정)
  if (ax.x * mx + ax.y * my <= 0) ax = ax * -1.;
  double tmax = -kInf; std::vector<double> t(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) { t[i] = (pts[i].x - apex.x) * ax.x + (pts[i].y - apex.y) * ax.y; tmax = std::max(tmax, t[i]); }
  Polyline out;
  for (double a = 0; a < tmax + step - 1e-12; a += step) {
    double sx = 0, sy = 0; int n = 0;
    for (size_t i = 0; i < pts.size(); ++i) if (t[i] >= a && t[i] < a + step) { sx += pts[i].x; sy += pts[i].y; ++n; }
    if (n >= 2) out.push_back({sx / n, sy / n});
  }
  return out.size() >= 2 ? out : Polyline{};
}

std::optional<ForkObs> find_fork(const cv::Mat& ymask, const BevGeometry& g, int min_area_px, double max_apex_y, double min_spread, int sub) {
  if (ymask.empty() || cv::countNonZero(ymask) == 0) return std::nullopt;
  cv::Mat lab, stats, cent; cv::Mat bin = ymask > 0;
  int n = cv::connectedComponentsWithStats(bin, lab, stats, cent, 8, CV_32S);
  std::optional<ForkObs> best;
  for (int i = 1; i < n; ++i) {
    if (stats.at<int>(i, cv::CC_STAT_AREA) < min_area_px) continue;
    // np.nonzero(lab==i) 는 행 우선 순서 -> [::sub]
    Polyline pts; long idx = 0;
    for (int v = 0; v < lab.rows; ++v) { const int* r = lab.ptr<int>(v); for (int u = 0; u < lab.cols; ++u) if (r[u] == i) { if (idx % sub == 0) pts.push_back(g.px_to_vehicle(u, v)); ++idx; } }
    size_t k = 0; for (size_t j = 1; j < pts.size(); ++j) if (pts[j].x < pts[k].x) k = j;
    double sy = 0; int ny = 0; for (auto& p : pts) if (p.x < pts[k].x + .02) { sy += p.y; ++ny; }
    Vec2 apex{pts[k].x, sy / ny};
    if (std::abs(apex.y) > max_apex_y) continue;
    Polyline lp, rp; for (auto& p : pts) { if (p.y > apex.y + .03) lp.push_back(p); if (p.y < apex.y - .03) rp.push_back(p); }
    if (lp.size() < 5 || rp.size() < 5) continue;
    auto ptp = [](const Polyline& q) { double lo = kInf, hi = -kInf; for (auto& p : q) { lo = std::min(lo, p.y); hi = std::max(hi, p.y); } return hi - lo; };
    auto meanx = [](const Polyline& q) { double s = 0; for (auto& p : q) s += p.x; return s / q.size(); };
    if (ptp(lp) < min_spread || ptp(rp) < min_spread) continue;
    if (meanx(lp) < apex.x + .03 || meanx(rp) < apex.x + .03) continue;
    Polyline la = fork_arm(lp, apex), ra = fork_arm(rp, apex);
    if (la.empty() || ra.empty()) continue;
    if (!best || apex.x < best->apex.x) best = ForkObs{apex, la, ra};
  }
  return best;
}
}  // namespace tt02
