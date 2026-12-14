// 사용: g++ -std=c++17 -O2 -I<ws>/src/tt02_core/include -I/usr/include/opencv4 plan_probe.cpp libtt02_core.a -lopencv_core -lopencv_imgproc -lpthread -o plan_probe
//       ./plan_probe <log80 폴더> <ROS 시각> [가상 횡이동 m] [가상 방향 deg] [가상 종이동 m]  (정지 시점 기록용: 촬영·스캔·현재 자세 동일 가정)
//       환경변수 LX = lidar_x 대조용 (기본 .17), K0·V0 = 계획 시점 곡률·속도 (기본 0, .2: 정지 가정). 출력 MIN = 검증 rollout 차체와 가장 가까운 점·이격(여유 0 기준)
// 실차 기록 1시점 재현: lane.csv 1행 + scan.csv 1행 -> LocalScene + LatticeSearch (정지 상태 가정: 촬영·스캔·현재 자세 동일)
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <map>
#include "tt02_core/missions.hpp"
#include "tt02_core/scan.hpp"
#include "tt02_core/tracking.hpp"
#include "tt02_core/safety.hpp"
using namespace tt02;
static std::vector<std::string> split_csv(const std::string& l) { std::vector<std::string> v; std::string c; bool q = false;
  for (char ch : l) { if (ch == '"') q = !q; else if (ch == ',' && !q) { v.push_back(c); c.clear(); } else c += ch; } v.push_back(c); return v; }
static std::vector<double> nums(const std::string& s) { std::vector<double> v; std::istringstream is(s); std::string w; while (is >> w) v.push_back(std::stod(w)); return v; }
static Polyline pl(const std::string& xs, const std::string& ys) { auto a = nums(xs), b = nums(ys); Polyline p; for (size_t i = 0; i < a.size() && i < b.size(); ++i) p.push_back({a[i], b[i]}); return p; }
int main(int argc, char** argv) {
  if (argc < 3) return 2;
  std::string dir = argv[1]; double T = std::stod(argv[2]);
  double dpose_y = argc > 3 ? std::stod(argv[3]) : 0, dpose_h = argc > 4 ? std::stod(argv[4]) * kPi / 180 : 0, dx = argc > 5 ? std::stod(argv[5]) : 0;
  std::ifstream lf(dir + "/lane.csv"); std::string l; std::getline(lf, l); auto H = split_csv(l); std::map<std::string, int> ix; for (size_t i = 0; i < H.size(); ++i) ix[H[i]] = i;
  std::vector<std::string> row; while (std::getline(lf, l)) { auto r = split_csv(l); if (std::stod(r[0]) > T) break; row = r; }
  if (row.empty()) { std::fprintf(stderr,"no prior row at %.4f\n",T); return 2; }
  LaneFrame f; f.stamp = 0; f.pose = {0, 0, 0}; f.pose_ok = true; f.center = pl(row[ix["center_x"]], row[ix["center_y"]]);
  f.has_left = row[ix["has_left"]] == "1"; f.has_right = row[ix["has_right"]] == "1";
  f.left = pl(row[ix["left_x"]], row[ix["left_y"]]); f.right = pl(row[ix["right_x"]], row[ix["right_y"]]);
  f.left_yellow = std::stoi(row[ix["left_yellow"]]); f.right_yellow = std::stoi(row[ix["right_yellow"]]);
  std::istringstream ob(row[ix["observed"]]); std::string seg;
  while (std::getline(ob, seg, '|')) { auto v = nums(seg); if (v.empty()) continue; ObservedLine o; o.kind = v[0] == 1 ? 'Y' : 'D'; for (size_t i = 1; i + 1 < v.size(); i += 2) o.xy.push_back({v[i], v[i + 1]}); f.observed.push_back(o); }
  std::ifstream sf(dir + "/scan.csv"); std::getline(sf, l); auto SH = split_csv(l); int ri = 0; for (size_t i = 0; i < SH.size(); ++i) if (SH[i] == "ranges") ri = int(i);
  std::vector<std::string> srow;
  while (std::getline(sf, l)) { auto r = split_csv(l); if (std::stod(r[0]) > T) break; srow = r; }
  if (srow.empty()) { std::fprintf(stderr,"no prior srow at %.4f\n",T); return 2; }
  auto rs = nums(srow[ri]); std::vector<float> rf(rs.begin(), rs.end());
  LidarConfig lc; lc.lx = getenv("LX") ? atof(getenv("LX")) : .17; Footprint fp; fp.front = .31; fp.rear = .08; fp.half = .09; ScanFrame sc;
  convert_scan(lc, fp, rf.data(), int(rf.size()), std::stod(srow[2]), std::stod(srow[3]), sc);
  DriveConfig c; c.fp = fp; c.lane_width = .52;
  Pose2 P{dx, dpose_y, dpose_h};   // 가상 현재 자세 (촬영 좌표 기준)
  Polyline pts; for (auto& q : sc.pts) pts.push_back(P.to_local(q));
  LocalScene road = LocalScene::build(&f, P, 0, 0, pts, c);
  Projection pv = project(road.frame.center, {0, 0});
  std::printf("lane t=%s scan t=%s pts=%zu road ok=%d d_left=%.2f d_right=%.2f lanes=", row[0].c_str(), srow[0].c_str(), pts.size(), road.ok, road.frame.d_left, road.frame.d_right);
  for (double x : road.frame.lanes) std::printf("%.2f ", x);
  std::printf(" veh d0=%.3f head=%.1fdeg lane_d=%.2f blocked=%d\n", pv.lateral, -pv.heading * 180 / kPi, road.lane_d, road.blocked);
  for (auto& pt : pts) std::printf("  ob x=%.3f y=%.3f\n",pt.x,pt.y);
  LatticeSearch pl_; pl_.cfg = c.avoid; pl_.fp = fp;
  const double K0 = getenv("K0") ? atof(getenv("K0")) : 0, V0 = getenv("V0") ? atof(getenv("V0")) : .2;   // 계획 시점 실제 곡률·속도 (motion.csv applied_k, speed)
  AvoidPlan ap = pl_.plan(road.frame, pts, K0, V0, {});
  std::printf("PLAN ok=%d reason=%s cost=%.2f min_clear=%.3f speed=%.2f expanded=%d checked=%d\n", ap.ok, ap.reason.c_str(), ap.cost, ap.min_clear, ap.speed, ap.expanded, ap.checked);
  if (ap.ok) { // 검증 rollout 재현: 최소 이격 점·자세
    Reference ref; ref.lattice = true; ref.build(ap.path); std::vector<Pose2> poses;
    rollout(ref, nullptr, Pose2{}, K0, std::max(.05, V0), std::min(pl_.cfg.horizon, ref.end() - .05), pl_.sm, poses, 1./kSteerRate, ap.speed);
    double best = 1e9; Vec2 bp{0,0}; for (auto& q : pts) { double cl = 1e9; SafetySupervisor::free_distance(poses, Polyline{q}, fp, 0., &cl); if (cl < best) { best = cl; bp = q; } }
    Projection qb = project(road.frame.center, bp);
    std::printf("MIN clear(margin0)=%.3f at pt x=%.2f y=%.2f (s=%.2f d=%.2f)\n", best, bp.x, bp.y, qb.station - pv.station, qb.lateral);
    for (size_t i = 0; i < poses.size(); i += 4) { Projection pp = project(road.frame.center, {poses[i].x, poses[i].y}); std::printf("  pose s=%.2f d=%.3f yaw_rel=%.1f\n", pp.station - pv.station, pp.lateral, (poses[i].yaw + pp.heading) * 180 / kPi); }
  }
  for (size_t i = 0; i < ap.s.size(); ++i) std::printf("  s=%.2f d=%.3f\n", ap.s[i], ap.d[i]);
}
