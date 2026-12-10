// C++ BevProjector vs 원본 Python BevProjector (tools/regression/bev_reference.py 출력) 대조
#include <cstdio>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include "tt02_core/bev.hpp"
using namespace tt02;
int main(int argc, char** argv) {
  if (argc < 3) { std::printf("usage: tool_bev_compare <yml> <ref_dir>\n"); return 2; }
  std::string d = std::string(argv[2]) + "/"; BevCalib c; std::string err;
  if (!c.load(argv[1], &err)) { std::printf("load fail: %s\n", err.c_str()); return 1; }
  BevProjector p; if (!p.init(c, 1.80, &err)) { std::printf("init fail %s\n", err.c_str()); return 1; }
  auto readf = [&](const char* n) { std::ifstream f(d + n, std::ios::binary); std::vector<float> v(size_t(p.width()) * p.height()); f.read((char*)v.data(), v.size() * 4); return v; };
  auto rx = readf("map_x.bin"), ry = readf("map_y.bin"); double mxd = 0; long nvalid = 0;
  for (int v = 0, i = 0; v < p.height(); ++v) for (int u = 0; u < p.width(); ++u, ++i) {
    mxd = std::max({mxd, (double)std::abs(p.map_x().at<float>(v, u) - rx[i]), (double)std::abs(p.map_y().at<float>(v, u) - ry[i])}); nvalid += rx[i] >= 0;
  }
  std::ifstream pf(d + "proj.txt"); double u, v, x, y, perr = 0; int n = 0;
  while (pf >> u >> v >> x >> y) { double cx, cy; p.image_px_to_vehicle(u, v, cx, cy); perr = std::max({perr, std::abs(cx - x), std::abs(cy - y)}); ++n; }
  cv::Mat img = cv::imread(d + "img.png"), ref = cv::imread(d + "bev_ref.png"), out; p.warp(img, out);
  cv::Mat diff; cv::absdiff(out, ref, diff); double mn, mx; cv::minMaxLoc(diff.reshape(1), &mn, &mx);
  std::printf("size %dx%d valid_px %ld | map max|diff| %.3e px | image_px_to_vehicle max|diff| %.3e m (n=%d) | warp max|diff| %.0f (8bit)\n", p.width(), p.height(), nvalid, mxd, perr, n, mx);
  int fork_bad = 0, fork_n = 0;
  std::ifstream ff(d + "fork_ref.txt"); double id, det, axr, ayr;
  while (ff >> id >> det >> axr >> ayr) {
    char nm[64]; std::snprintf(nm, sizeof nm, "fork_%02d.png", int(id)); cv::Mat m = cv::imread(d + nm, cv::IMREAD_GRAYSCALE);
    auto f = find_fork(m, p.geometry()); ++fork_n;
    bool ok = (det < 0) ? !f : (f && std::abs(f->apex.x - axr) < 1e-9 && std::abs(f->apex.y - ayr) < 1e-9);
    if (!ok) { ++fork_bad; std::printf("  fork %d mismatch: ref det=%d (%.4f,%.4f) cpp %s (%.4f,%.4f)\n", int(id), int(det), axr, ayr, f ? "det" : "none", f ? f->apex.x : 0., f ? f->apex.y : 0.); }
  }
  std::printf("find_fork: %d/%d 일치\n", fork_n - fork_bad, fork_n);
  return (mxd < 1e-2 && perr < 1e-6 && mx <= 1 && !fork_bad) ? 0 : 1;
}
// (추가) find_fork 대조: tool_bev_compare <yml> <ref_dir> fork
