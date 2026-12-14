// Run80 기록(log80 폴더) 개루프 재생: 기록된 motion/scan/lane/signs 를 수신 시각 순서로 DriveCore 에 넣고,
// 기록된 계획·제어 주기 시각에 plan_tick/control_tick 을 호출해 미션·경로·막힘 판정을 다시 계산한다.
// - 차량 운동은 기록값 그대로(개루프): 재생 결과가 기록과 달라진 이후의 주행은 재현하지 않는다 (판정 시점·계획 성공 여부 비교용)
// - 설정: drive_node.cpp 의 load_config() 를 그대로 추출해 기록 폴더의 run80.yaml(tt02_drive) 로 읽음 (build_replay.sh)
// - LaserScan range_min/max: scan.csv 에 있으면 사용, 없으면(R3 이전 기록) NaN -> lidar_range_max_fallback
// 사용: replay80 <log80 폴더> [시작 s] [끝 s]   (시각 = ROS 시각 - 기록 첫 시각 정수부가 아닌 절대값의 끝 3자리 표시)
// RUN80_CONFIG=<yaml> 로 동일 기록에 새 설정 적용. RUN80_TIMING=1 이면
// 출발 허가 중 코어 호출 시간 측정 (조향은 cmd.csv 수신 시각, ROS/센서 처리 제외).
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <numeric>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include "tt02_core/drive_core.hpp"
#include "tt02_core/scan.hpp"
using namespace tt02;

static std::vector<std::string> split_csv(const std::string& l) {
  std::vector<std::string> v; std::string c; bool q = false;
  for (char ch : l) { if (ch == '"') q = !q; else if (ch == ',' && !q) { v.push_back(c); c.clear(); } else c += ch; }
  v.push_back(c); return v;
}
static std::vector<double> nums(const std::string& s) { std::vector<double> v; std::istringstream is(s); std::string w; while (is >> w) v.push_back(std::stod(w)); return v; }
static double num(const std::string& s) { try { return std::stod(s); } catch (...) { return kNaN; } }
struct Table { std::map<std::string, int> ix; std::vector<std::vector<std::string>> rows;
  bool load(const std::string& p) { std::ifstream f(p); std::string l; if (!std::getline(f, l)) return false; auto h = split_csv(l);
    for (size_t i = 0; i < h.size(); ++i) ix[h[i]] = int(i); while (std::getline(f, l)) rows.push_back(split_csv(l)); return true; }
  bool has(const char* k) const { return ix.count(k); }
  const std::string& s(size_t r, const char* k) const { return rows[r][ix.at(k)]; }
  double d(size_t r, const char* k) const { return num(s(r, k)); } };
static Polyline pl(const std::string& xs, const std::string& ys) { auto a = nums(xs), b = nums(ys); Polyline p; for (size_t i = 0; i < a.size() && i < b.size(); ++i) p.push_back({a[i], b[i]}); return p; }

// ---- run80.yaml(tt02_drive 절) -> declare_parameter 대체 ----
struct Params {
  std::map<std::string, std::string> kv;
  void load(const std::string& path) {
    std::ifstream f(path); std::string l; bool in = false;
    while (std::getline(f, l)) {
      if (!l.empty() && l[0] != ' ' && l[0] != '#') { in = l.rfind("tt02_drive:", 0) == 0; continue; }
      if (!in) continue;
      auto h = l.find('#'); if (h != std::string::npos) l = l.substr(0, h);
      auto c = l.find(':'); if (c == std::string::npos) continue;
      std::string k = l.substr(0, c), v = l.substr(c + 1);
      auto trim = [](std::string x) { size_t a = x.find_first_not_of(" \t"), b = x.find_last_not_of(" \t"); return a == std::string::npos ? std::string() : x.substr(a, b - a + 1); };
      k = trim(k); v = trim(v); if (k.empty() || v.empty() || k == "ros__parameters") continue;
      kv[k] = v;
    }
  }
  template <class T> T declare_parameter(const std::string& n, T def);
};
template <> double Params::declare_parameter<double>(const std::string& n, double d) { auto i = kv.find(n); return i == kv.end() ? d : num(i->second); }
template <> int Params::declare_parameter<int>(const std::string& n, int d) { auto i = kv.find(n); return i == kv.end() ? d : int(num(i->second)); }
template <> bool Params::declare_parameter<bool>(const std::string& n, bool d) { auto i = kv.find(n); return i == kv.end() ? d : i->second == "true"; }
template <> std::string Params::declare_parameter<std::string>(const std::string& n, std::string d) {
  auto i = kv.find(n); if (i == kv.end()) return d; std::string v = i->second;
  if (v.size() >= 2 && (v[0] == '"' || v[0] == '\'')) v = v.substr(1, v.size() - 2); return v; }
template <> std::vector<double> Params::declare_parameter<std::vector<double>>(const std::string& n, std::vector<double> d) {
  auto i = kv.find(n); if (i == kv.end()) return d; std::string v = i->second; for (char& ch : v) if (ch == '[' || ch == ']' || ch == ',') ch = ' '; return nums(v); }
template <> std::vector<std::string> Params::declare_parameter<std::vector<std::string>>(const std::string& n, std::vector<std::string> d) {
  auto i = kv.find(n); if (i == kv.end()) return d; std::string v = i->second; std::vector<std::string> out; std::string cur;
  for (char ch : v) { if (ch == '[' || ch == ']' || ch == '"' || ch == '\'' || ch == ' ') continue; if (ch == ',') { out.push_back(cur); cur.clear(); } else cur += ch; }
  if (!cur.empty()) out.push_back(cur); return out; }
struct Loader : Params {
#include "load_config.inc"   // drive_node.cpp DriveConfig load_config() 원문 (build_replay.sh 가 추출)
};

int main(int argc, char** argv) {
  if (argc < 2) { std::fprintf(stderr, "사용: replay80 <log80 폴더> [시작 s] [끝 s]\n"); return 2; }
  const std::string dir = argv[1];
  const bool timing = std::getenv("RUN80_TIMING") != nullptr;
  const char* config = std::getenv("RUN80_CONFIG");
  if (config && !std::ifstream(config)) { std::fprintf(stderr,"invalid RUN80_CONFIG\n"); return 2; }
  Loader P; P.load(config ? std::string(config) : dir + "/run80.yaml"); DriveConfig cfg = P.load_config();
  LidarConfig lc; lc.lx = P.declare_parameter<double>("lidar_x", .17); lc.ly = P.declare_parameter<double>("lidar_y", 0.);
  lc.angle_offset = P.declare_parameter<double>("angle_offset_deg", 180.) * kPi / 180.; lc.inverted = P.declare_parameter<bool>("lidar_inverted", false);
  lc.self_boxes = P.declare_parameter<std::vector<double>>("self_boxes", {}); if (lc.self_boxes.size() < 4) lc.self_boxes.clear();
  lc.sensor_range_max = P.declare_parameter<double>("lidar_range_max_fallback", lc.sensor_range_max);
  Table M, S, L, G, D, C, commands;
  if (!M.load(dir + "/motion.csv") || !S.load(dir + "/scan.csv") || !L.load(dir + "/lane.csv") || !D.load(dir + "/drive.csv")) { std::fprintf(stderr, "csv 없음\n"); return 2; }
  G.load(dir + "/signs.csv"); C.load(dir + "/control.csv");
  const double t0 = argc > 2 ? std::stod(argv[2]) : -1e18, t1 = argc > 3 ? std::stod(argv[3]) : 1e18;
  // 사건: (수신 시각, 종류, 행)
  struct Ev { double t; int kind; size_t r; };   // 0 motion 1 scan 2 lane 3 signs 4 plan 5 control
  std::vector<Ev> ev;
  for (size_t r = 0; r < M.rows.size(); ++r) ev.push_back({M.d(r, "t_rx"), 0, r});
  for (size_t r = 0; r < S.rows.size(); ++r) ev.push_back({S.d(r, "t_rx"), 1, r});
  for (size_t r = 0; r < L.rows.size(); ++r) ev.push_back({L.d(r, "t_rx"), 2, r});
  for (size_t r = 0; r < G.rows.size(); ++r) if (r == 0 || G.s(r, "seq") != G.s(r - 1, "seq")) ev.push_back({G.d(r, "t_rx"), 3, r});
  for (size_t r = 0; r < D.rows.size(); ++r) ev.push_back({D.d(r, "t"), 4, r});
  for (size_t r = 0; r < C.rows.size(); ++r) ev.push_back({C.d(r, "t"), 5, r});
  if (timing && commands.load(dir + "/cmd.csv") && commands.has("topic") && commands.has("t_rx")) {
    for (size_t r = 0; r < commands.rows.size(); ++r)
      if (commands.s(r,"topic")=="steer") ev.push_back({commands.d(r,"t_rx"),6,r});
  }
  std::vector<double> plan_time, control_time, steer_time;
  using Clock = std::chrono::steady_clock;
  std::stable_sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.t < b.t; });
  DriveCore core(cfg); bool started = false; std::string last_mode; int diff_mode = 0, n_plan = 0;
  std::printf("t,odo,rec_mode,mode,reason,avoid_reason,arbiter,arb_reject,arb_dev,source,v_cap,path_ok,lane_blocked,block_s,path_blocked,path_block_s,veh_d,veh_h_deg,road_dl,road_dr,plan_ms,cap_source,info\n");
  for (auto& e : ev) {
    if (e.kind == 0) { MotionState s; s.rx = e.t; s.stamp = M.d(e.r, "stamp"); s.odo = M.d(e.r, "odo"); s.pose = {M.d(e.r, "x"), M.d(e.r, "y"), M.d(e.r, "h")};
      s.k_applied = M.d(e.r, "applied_k"); s.speed = M.d(e.r, "speed"); s.ok = M.d(e.r, "ok") > .5; core.on_motion(s); }
    else if (e.kind == 1) { ScanFrame f; f.stamp = S.d(e.r, "stamp"); f.rx = e.t; auto rs = nums(S.s(e.r, "ranges")); std::vector<float> rf(rs.begin(), rs.end());
      double rmin = S.has("range_min") ? S.d(e.r, "range_min") : kNaN, rmax = S.has("range_max") ? S.d(e.r, "range_max") : kNaN;
      convert_scan(lc, cfg.fp, rf.data(), int(rf.size()), S.d(e.r, "angle_min"), S.d(e.r, "angle_inc"), f, rmin, rmax); core.on_scan(f); }
    else if (e.kind == 2) { LaneFrame f; f.stamp = L.d(e.r, "stamp"); f.seq = uint32_t(L.d(e.r, "seq")); f.pose_ok = L.s(e.r, "pose_ok") == "1"; f.odo = L.d(e.r, "odo");
      f.pose = {L.d(e.r, "x"), L.d(e.r, "y"), L.d(e.r, "yaw")}; f.center = pl(L.s(e.r, "center_x"), L.s(e.r, "center_y"));
      f.has_left = L.s(e.r, "has_left") == "1"; f.has_right = L.s(e.r, "has_right") == "1";
      f.left = pl(L.s(e.r, "left_x"), L.s(e.r, "left_y")); f.right = pl(L.s(e.r, "right_x"), L.s(e.r, "right_y"));
      f.left_yellow = int(L.d(e.r, "left_yellow")); f.right_yellow = int(L.d(e.r, "right_yellow"));
      std::istringstream ob(L.s(e.r, "observed")); std::string seg;
      while (std::getline(ob, seg, '|')) { auto v = nums(seg); if (v.empty()) continue; ObservedLine o; o.kind = v[0] == 1 ? 'Y' : 'D';   // drive_node 와 동일 (kind 1 = Y)
        for (size_t i = 1; i + 1 < v.size(); i += 2) o.xy.push_back({v[i], v[i + 1]}); f.observed.push_back(o); }
      f.stop_line_x = L.d(e.r, "stop_line_x"); f.fork_x = L.d(e.r, "fork_x"); core.on_lane(f); }
    else if (e.kind == 3) { SignFrame f; f.stamp = G.d(e.r, "stamp"); f.seq = uint32_t(G.d(e.r, "seq"));
      for (size_t r = e.r; r < G.rows.size() && G.s(r, "seq") == G.s(e.r, "seq"); ++r) f.dets.push_back({G.s(r, "cls"), G.d(r, "conf"), G.d(r, "x"), G.d(r, "y"), f.stamp});
      core.on_signs(f); }
    else if (e.kind == 5 || e.kind == 6) {
      const auto begin=Clock::now();
      if (e.kind == 5) core.control_tick(e.t);
      else core.steer_tick(e.t);
      if (timing && started) (e.kind==5 ? control_time : steer_time).push_back(
          std::chrono::duration<double,std::milli>(Clock::now()-begin).count());
    }
    else if (e.kind == 4) {
      if (started && D.s(e.r, "started") == "0") { core.stop("log"); started = false; }
      if (!started && D.s(e.r, "started") == "1") { auto sr = core.start(e.t); started = sr.ok; if (!sr.ok) std::fprintf(stderr, "start 거부 %.3f: %s\n", e.t, sr.reason.c_str()); }
      PlanTelemetry p = core.plan_tick(e.t);
      if (timing && started) plan_time.push_back(p.ms);
      const std::string rec = D.s(e.r, "path_mode"); ++n_plan; if (rec != p.path_mode) ++diff_mode;
      if (e.t < t0 || e.t > t1) continue;
      std::printf("%.4f,%s,%s,%s,%s,%s,%s,%s,%.3f,%s,%.2f,%d,%d,%.2f,%d,%.2f,%.3f,%.1f,%.2f,%.2f,%.4f,%s,\"%s\"\n", e.t, D.s(e.r, "odo").c_str(), rec.c_str(), p.path_mode.c_str(),
                  p.reason.c_str(), p.avoid_reason.c_str(), p.arbiter, p.arb_reject, p.arb_dev, p.source, p.v_cap, p.path_ok, p.lane_blocked, p.block_s, p.path_blocked,
                  p.path_block_s, p.veh_d, p.veh_h * 180 / kPi, p.road_dl, p.road_dr, p.ms, p.cap_source.c_str(), p.info.c_str());
    }
  }
  auto report=[](const char* label, std::vector<double>& ms, double period) {
    if (ms.empty()) return;
    std::sort(ms.begin(),ms.end());
    std::fprintf(stderr,"%s n=%zu mean=%.4f p95=%.4f max=%.4f ms over_budget=%zu\n",label,ms.size(),
      std::accumulate(ms.begin(),ms.end(),0.)/ms.size(),ms[size_t(std::ceil(.95*ms.size()))-1],ms.back(),
      size_t(ms.end()-std::upper_bound(ms.begin(),ms.end(),period)));
  };
  report("plan",plan_time,50.);
  report("steer",steer_time,1000./kSteerRate);
  report("control",control_time,20.);
  std::fprintf(stderr, "plan %d 주기 중 기록과 path_mode 다름 %d (개루프: 판정이 달라진 이후 차이는 정상)\n", n_plan, diff_mode);
}
