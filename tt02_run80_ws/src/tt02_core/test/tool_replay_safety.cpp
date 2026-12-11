// Run78A 기록 재현: 각 제어 샘플을 Run80 SafetySupervisor 로 재평가 (기록 기반 검증).
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include "tt02_core/safety.hpp"
using namespace tt02;
int main(int argc, char** argv) {
  if (argc < 2) { std::cerr << "usage: tool_replay_safety cases.txt [self_boxes...]\n"; return 2; }
  std::ifstream f(argv[1]);
  LidarConfig lc; for (int i = 2; i < argc; ++i) lc.self_boxes.push_back(std::atof(argv[i]));
  SafetySupervisor sup; Footprint fp;
  std::string line, tag;
  int n = 0, blocked_old = 0, allowed_new_on_blocked = 0, old_allow = 0, new_allow = 0, old_tgt = 0;
  std::map<std::string, int> reasons, reasons_blocked;
  struct C { int i; double ros, mono; int seq; double tgt, v, k, pst, px, py, pyaw; int pok; double plan, sst, sx, sy, syaw; int sok; double amin, ainc, oldage; int us, auth; } c{};
  Polyline path; std::vector<float> rng; int min_beams = 1 << 30, min_valid = 1 << 30, max_self = 0;
  auto eval = [&]() {
    ScanFrame sf; sf.stamp = c.sst; sf.pose = {c.sx, c.sy, c.syaw}; sf.pose_ok = c.sok;
    convert_scan(lc, fp, rng.data(), int(rng.size()), c.amin, c.ainc, sf);
    SafetyInput in; in.now = c.ros; in.pose = {c.px, c.py, c.pyaw}; in.pose_stamp = c.pst; in.pose_ok = c.pok;
    in.k = c.k; in.speed = c.v; in.scan = &sf; in.path_world = &path; in.planner_stamp = c.plan; in.v_request = c.tgt;
    auto r = sup.check(in);
    ++n; min_beams = std::min(min_beams, sf.n_beams); min_valid = std::min(min_valid, sf.n_valid); max_self = std::max(max_self, sf.n_self);
    bool newok = c.tgt > 0 && r.v_allow >= .03 && !r.brake;
    if (c.tgt > 0) ++old_tgt;
    if (c.auth) ++old_allow;
    if (newok) ++new_allow;
    reasons[r.reason]++;
    bool old_block = c.tgt > 0 && c.oldage > 300;
    if (old_block) {
      ++blocked_old; reasons_blocked[r.reason]++;
      if (newok) ++allowed_new_on_blocked;
      std::printf("blocked t=%.3f seq=%d tgt=%.2f v=%.2f old_scan_age=%.0fms new_scan_age=%.0fms -> new %s v_allow=%.2f s_free=%.2f clear=%.3f pts=%d self=%d\n",
                  c.ros, c.seq, c.tgt, c.v, c.oldage, r.scan_age * 1000, r.reason.c_str(), r.v_allow, std::min(9.99, r.s_free), std::min(9.99, r.clear), r.n_points, sf.n_self);
    }
  };
  bool have = false;
  while (std::getline(f, line)) {
    std::istringstream s(line); s >> tag;
    if (tag == "CASE") {
      s >> c.i >> c.ros >> c.mono >> c.seq >> c.tgt >> c.v >> c.k >> c.pst >> c.px >> c.py >> c.pyaw >> c.pok >> c.plan >> c.sst >> c.sx >> c.sy >> c.syaw >> c.sok >> c.amin >> c.ainc >> c.oldage >> c.us >> c.auth;
      path.clear(); have = false;
    } else if (tag == "PATH") { double x, y; while (s >> x >> y) path.push_back({x, y}); }
    else if (tag == "SCAN") { rng.clear(); int mm; while (s >> mm) rng.push_back(mm > 0 ? mm / 1000.f : NAN); have = true; eval(); }
  }
  (void)have;
  std::printf("\nsamples=%d target>0=%d old_authorized=%d new_allowed=%d\n", n, old_tgt, old_allow, new_allow);
  std::printf("old blocked by plan-scan-age>300ms with target>0: %d, new supervisor allows: %d\n", blocked_old, allowed_new_on_blocked);
  for (auto& kv : reasons_blocked) std::printf("  blocked-sample new reason %-20s %d\n", kv.first.c_str(), kv.second);
  for (auto& kv : reasons) std::printf("  all-sample new reason %-20s %d\n", kv.first.c_str(), kv.second);
  std::printf("scan stats: min n_beams=%d (기준 %d) min n_valid=%d (기준 %d) max n_self=%d\n", min_beams, sup.cfg.min_beams, min_valid, sup.cfg.min_valid, max_self);
}
