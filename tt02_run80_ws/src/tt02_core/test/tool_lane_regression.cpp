// 회귀 비교용: 매니페스트의 합성 마스크 시퀀스를 C++ LaneExtractor 로 처리, 결과를 텍스트로 출력.
#include <fstream>
#include <iostream>
#include <sstream>
#include <opencv2/imgcodecs.hpp>
#include "tt02_core/lane.hpp"
using namespace tt02;
static void dump(std::ostream& o, const char* tag, const Polyline& p) {
  o << tag << " " << p.size(); for (auto& q : p) o << " " << q.x << " " << q.y; o << "\n";
}
int main(int argc, char** argv) {
  if (argc < 3) { std::cerr << "usage: tool_lane_regression dir out.txt\n"; return 2; }
  std::string dir = argv[1]; std::ifstream mf(dir + "/manifest.txt"); std::ofstream out(argv[2]); out.precision(9);
  BevGeometry g; LaneParams P; std::string tag; std::unique_ptr<LaneExtractor> ex; bool geo_only = false;
  std::string line;
  while (std::getline(mf, line)) {
    std::istringstream s(line); s >> tag;
    if (tag == "CASE") { std::string kind; int go, n; s >> kind >> go >> n; geo_only = go; ex.reset(new LaneExtractor(P, g)); out << "CASE " << kind << " " << go << "\n"; }
    else if (tag == "FRAME") {
      std::string name; int n; double t; s >> name >> n >> t;
      std::vector<cv::Mat> inst; for (int i = 0; i < n; ++i) inst.push_back(cv::imread(dir + "/" + name + "_i" + std::to_string(i) + ".png", cv::IMREAD_GRAYSCALE));
      cv::Mat y = cv::imread(dir + "/" + name + "_y.png", cv::IMREAD_GRAYSCALE);
      auto r = ex->extract(inst, y, "center", t, geo_only);
      out << "FRAME " << name << " " << (r.info.empty() ? "-" : r.info) << " " << r.cdir << " " << r.phase << " " << r.curv_ff << " " << r.curv_ahead
          << " " << r.n_zig << " " << r.n_dash << " " << r.legacy_curve << " " << r.legacy_x << "\n";
      dump(out, "PATH", r.path); dump(out, "LEFT", r.has_left ? r.left.xy : Polyline{}); dump(out, "RIGHT", r.has_right ? r.right.xy : Polyline{});
      dump(out, "ROAD", r.road_reference);
    }
  }
  cv::Mat gray = cv::imread(dir + "/stop_gray.png", cv::IMREAD_GRAYSCALE), valid = cv::imread(dir + "/valid.png", cv::IMREAD_GRAYSCALE);
  Polyline L, R; for (int i = 0; i < 50; ++i) { double x = .45 + 1.35 * i / 49.; L.push_back({x, .26}); R.push_back({x, -.26}); }
  out << "STOP " << detect_stop_line(gray, &L, &R, valid, g, .52) << " " << detect_stop_line(gray, &L, nullptr, valid, g, .52) << "\n";
}
