// R2-D 갈림길 회귀 시험: 실제 분기·합류 형상(sim Road br_*) 폐루프 + V/방향 판단 분리 + V 오인 거부 + 카메라-LiDAR 장애물 매칭.
// 합성값이며 실차 검증이 아님. 모터·ROS 미사용.
#include <cstdio>
#include <cstdarg>
#include <cstring>
#include "sim_world.hpp"
#if __has_include("tt02_core/fork.hpp")
#include "tt02_core/fork.hpp"
#define HAVE_FORK 1
#endif
using namespace tt02; using namespace sim;

static int fails = 0;
static void check(const char* name, bool ok, const std::string& detail = "") { std::printf("%-34s %s %s\n", name, ok ? "PASS" : "FAIL", detail.c_str()); fails += !ok; }
static DriveConfig base() { DriveConfig c; c.mission.start_state = "WAIT_START"; c.mission.v_cruise = .5; return c; }
static Road branch_road() { Road r; r.build({{24, 0}}); r.lanes = {0.}; r.edge = .26; r.br_s0 = 6.0; return r; }

struct BranchTrace {
  bool committed = false, exited = false, obstacle = false, cam_rejected = false, no_plan = false; double commit_t = -1, stop_gap = kNaN, lat_mid = kNaN, t_stopped_before_apex = -1;
  std::string last_reason, modes;
};
static BranchTrace trace(const Road& r, const Options& o, Metrics& m, DriveConfig cfg = base()) {
  BranchTrace b; Footprint fp; const double apex = r.branch() ? r.apex_s() : o.fork_s, mid = r.branch() ? r.br_s0 + r.br_div + r.br_par / 2 : kNaN;
  m = run(r, cfg, o, [&](double t, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
    if (p.path_mode == "BRANCH:committed" && !b.committed) { b.committed = true; b.commit_t = t; }
    if (b.committed && p.path_mode == "LANE") b.exited = true;
    if (p.path_mode == "OBSTACLE") b.obstacle = true;
    if (p.cap_source == "blocked_no_plan") b.no_plan = true;   // (R3.1h) 진입 시도 = 공통 계획기 경로 없음 -> 감속 + 기본 경로 유지
    if (p.reason.rfind("fork_rejected:obstacle", 0) == 0) b.cam_rejected = true;
    if (b.modes.find(p.path_mode) == std::string::npos) b.modes += p.path_mode + " ";
    Projection pr = r.proj({pose.x, pose.y});
    if (std::isfinite(mid) && std::abs(pr.station - mid) < .05) b.lat_mid = pr.lateral;
    if (c.speed < .003 && pr.station + fp.front < apex && t > 2 && b.t_stopped_before_apex < 0) { b.t_stopped_before_apex = t; b.stop_gap = apex - pr.station - fp.front; }
    b.last_reason = p.reason + "/" + p.cap_source;
  });
  return b;
}
static std::string fmt(const char* f, ...) { char buf[256]; va_list a; va_start(a, f); std::vsnprintf(buf, sizeof buf, f, a); va_end(a); return buf; }

int main(int argc, char** argv) {
  const char* only = argc > 1 ? argv[1] : nullptr;
  auto want = [&](const char* n) { return !only || !std::strcmp(only, n); };
  Options vo; vo.verbose = only != nullptr;
  // ---------- 1. 표지판 A / B: 선택 차로로 분기 -> 합류 -> 차선 주행 ----------
  for (char sg : {'A', 'B'}) {
    const char* n = sg == 'A' ? "branch_sign_A" : "branch_sign_B";
    if (!want(n)) continue;
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = sg; o.s_end = r.merge_s() + 3; o.t_max = 60;
    Metrics m; BranchTrace b = trace(r, o, m);
    bool side = sg == 'A' ? b.lat_mid > .30 : b.lat_mid < -.30;
    check(n, b.committed && b.exited && side && m.reached && !m.offroad && !m.collided,
          fmt("committed=%d exited=%d lat_mid=%.3f reached=%d offroad=%d lat_err max=%.3f t=%.1f modes=%s", b.committed, b.exited, b.lat_mid, m.reached, m.offroad, pct(m.lat_err, 1.), m.t_end, b.modes.c_str()));
  }
  // ---------- 2. 표지판 없음: 임의 방향 금지 -> 꼭짓점 앞 정지·대기 (출발 상태 BRANCH 포함) ----------
  for (const char* st : {"WAIT_START", "BRANCH"}) {
    std::string n = std::string("branch_no_sign") + (std::strcmp(st, "BRANCH") ? "" : "_start_branch");
    if (!want(n.c_str())) continue;
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = 0; o.s_end = r.merge_s() + 3; o.t_max = 30;
    DriveConfig cfg = base(); cfg.mission.start_state = st;
    Metrics m; BranchTrace b = trace(r, o, m, cfg);
    check(n.c_str(), !b.committed && b.t_stopped_before_apex > 0 && b.stop_gap > .50 && b.stop_gap < .80 && !m.reached && !m.offroad && !m.collided && m.stopped_t > 0,
          fmt("committed=%d stopped_before_apex_t=%.1f bumper_gap=%.3f offroad=%d last=%s", b.committed, b.t_stopped_before_apex, b.stop_gap, m.offroad, b.last_reason.c_str()));
  }
  // ---------- 3. 늦은 표지판: 정지·대기 중 재탐색으로 표지판 확인 후 진행 ----------
  if (want("branch_late_sign")) {
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = 'A'; o.sign_ds = -.20; o.sign_t0 = 20; o.s_end = r.merge_s() + 3; o.t_max = 60;
    Metrics m; BranchTrace b = trace(r, o, m);
    check("branch_late_sign", b.t_stopped_before_apex > 0 && b.t_stopped_before_apex < o.sign_t0 && b.committed && b.commit_t >= o.sign_t0 && b.lat_mid > .30 && m.reached && !m.offroad,
          fmt("stopped_t=%.1f commit_t=%.1f lat_mid=%.3f reached=%d offroad=%d", b.t_stopped_before_apex, b.commit_t, b.lat_mid, m.reached, m.offroad));
  }
  // ---------- 4. V 오인 거부: 3차로 점선쌍 관측 중 V (multi74) ----------
  if (want("fork_false_dash_pair")) {
    Road r; r.build({{20, 0}}); Options o = vo; o.fork_s = 6.0; o.fork_sign = 'A'; o.s_end = 12; o.t_max = 40;
    Metrics m; BranchTrace b = trace(r, o, m);
    check("fork_false_dash_pair", !b.committed && m.reached && !m.offroad, fmt("committed=%d reached=%d modes=%s", b.committed, m.reached, b.modes.c_str()));
  }
  // ---------- 5. V 오인 거부: 장애물 구간 입구 노란선 (점선 미관측, 카메라 장애물 장면) ----------
  if (want("fork_false_obstacle_entry")) {
    Road r; r.build({{22, 0}}); Options o = vo; o.fork_s = 6.0; o.fork_sign = 0; o.hide_dash_s1 = 6.6; o.s_end = 13; o.t_max = 50;   // V 관측 구간(4.2~5.6)에는 흰 점선 미관측 -> 점선쌍 거부가 아닌 장애물 장면 거부를 시험
    o.boxes = {{2.5, .52, .15, .15}, {2.6, -.52, .15, .15}, {6.0, 0., .15, .15}};   // world x (= station - 3): station 5.5/5.6 옆 차로, 9.0 자차 차로
    Metrics m; BranchTrace b = trace(r, o, m);
    check("fork_false_obstacle_entry", !b.committed && b.obstacle && m.reached && !m.collided && !m.offroad,
          fmt("committed=%d obstacle_mission=%d reached=%d collided=%d min_clear=%.3f modes=%s", b.committed, b.obstacle, m.reached, m.collided, m.min_clear, b.modes.c_str()));
  }
  // ---------- 6. 장애물 미션 진입: 카메라 obstacle 이 LiDAR 군집과 매칭될 때만 (매칭 안 되면 정지 대기) ----------
  if (want("obstacle_unmatched_camera")) {
    Road r; r.build({{16, 0}}); Options o = vo; o.boxes = {{4.0, 0., .15, .15}}; o.obstacle_det_dy = .80; o.s_end = 10; o.t_max = 30;   // station 7.0
    Metrics m; BranchTrace b = trace(r, o, m);
    check("obstacle_unmatched_camera", !b.obstacle && !m.collided && !m.reached && m.stopped_t > 0,
          fmt("obstacle_mission=%d collided=%d min_clear=%.3f stopped=%d last=%s", b.obstacle, m.collided, m.min_clear, m.stopped_t > 0, b.last_reason.c_str()));
  }
  // ---------- 7. 갈림길 종료 후 다음 미션 진입 (연쇄 실패 방지): 합류 후 단일 차로 장애물 -> 장애물 미션 진입, 회피 불가 시 정지 ----------
  if (want("branch_then_obstacle")) {
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = 'A'; o.s_end = r.merge_s() + 6; o.t_max = 60;
    o.boxes = {{r.merge_s() + 2.5 - 3, 0., .15, .15}};
    Metrics m; BranchTrace b = trace(r, o, m);
    // (R3.1h) 진입은 계획 가능할 때만: 단일 차로 = 회피 경로 없음 -> 미진입·감속(blocked_no_plan) + SafetySupervisor 정지가 정답 (R3.1g 까지는 진입 후 경로 없음 정지)
    check("branch_then_obstacle", b.committed && b.exited && !b.obstacle && b.no_plan && !m.collided && !m.offroad && m.stopped_t > 0,
          fmt("committed=%d exited=%d obstacle_mission=%d no_plan=%d collided=%d min_clear=%.3f stopped=%d", b.committed, b.exited, b.obstacle, b.no_plan, m.collided, m.min_clear, m.stopped_t > 0));
  }
  // R3-7: 통과 가능한 배치 (합류 1.0 m 후 좌측 차로가 추가되는 2차로) -> 갈림길 진입·종료 + 후속 장애물 회피 완주
  //   (branch_then_obstacle 은 단일 차로라 회피 공간이 없어 안전 정지가 정답인 시험)
  if (want("branch_then_obstacle_pass")) {
    Road r = branch_road(); r.wide_s = r.merge_s() + 1.0;
    Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = 'A'; o.s_end = r.merge_s() + 7; o.t_max = 80; o.lane_colors = true;
    o.boxes = {{r.merge_s() + 3.0 - 3, 0., .15, .15}};
    Metrics m; BranchTrace b = trace(r, o, m);
    check("branch_then_obstacle_pass", b.committed && b.exited && b.obstacle && m.reached && !m.collided && !m.offroad,
          fmt("committed=%d exited=%d obstacle_mission=%d reached=%d collided=%d offroad=%d min_clear=%.3f t=%.1f modes=%s", b.committed, b.exited, b.obstacle,
              m.reached, m.collided, m.offroad, m.min_clear, m.t_end, b.modes.c_str()));
  }
  // (R3.1d) 실차 run80_20261212_003813 유형: 꼭짓점 위 표지판 기둥(LiDAR 만, 직진 차로 중앙) + 꼭짓점 앞 옆 상자(카메라 장애물 장면 일시 거부)
  //   기대: 장애물 미션 미진입(A안), 장면 거부 만료 후 같은 꼭짓점 재인식, 분기 경로 기준 검사 통과 -> 갈림길 진입·종료, 무충돌
  for (char sg : {'A', 'B'}) {
    const char* n = sg == 'A' ? "branch_apex_pole_scene_A" : "branch_apex_pole_scene_B";
    if (!want(n)) continue;
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = sg; o.s_end = r.merge_s() + 3; o.t_max = 60;
    o.boxes = {{r.apex_s() - 3, 0., .035, .035, false, true}, {r.apex_s() - 1.3 - 3, sg == 'A' ? -.45 : .45, .15, .15}};
    Metrics m; BranchTrace b = trace(r, o, m);
    bool side = sg == 'A' ? b.lat_mid > .30 : b.lat_mid < -.30;
    check(n, b.cam_rejected && b.committed && b.exited && side && !b.obstacle && m.reached && !m.offroad && !m.collided,
          fmt("cam_rejected=%d committed=%d exited=%d lat_mid=%.3f obstacle_mission=%d reached=%d collided=%d min_clear=%.3f modes=%s last=%s", b.cam_rejected, b.committed, b.exited, b.lat_mid,
              b.obstacle, m.reached, m.collided, m.min_clear, b.modes.c_str(), b.last_reason.c_str()));
  }
  // (R3.1d) 분기 경로 위 장애물: 선택 방향 차로 안 상자 -> 진입하지 않고 감속·꼭짓점 앞 정지 (회피 없음), 무충돌
  if (want("branch_path_blocked")) {
    Road r = branch_road(); Options o = vo; o.fork_s = r.apex_s(); o.fork_sign = 'A'; o.s_end = r.merge_s() + 3; o.t_max = 30;
    o.boxes = {{r.apex_s() + .4 - 3, .30, .15, .15, false, true}};   // 꼭짓점 0.4 m 뒤 A 차로 (카메라 미검출: 장애물 미션 대신 분기 경로 검사만 시험)
    Metrics m; BranchTrace b = trace(r, o, m);
    check("branch_path_blocked", !b.committed && b.t_stopped_before_apex > 0 && !m.collided && !m.offroad && b.last_reason.find("branch_path_blocked") != std::string::npos,
          fmt("committed=%d stopped_before_apex_t=%.1f bumper_gap=%.3f collided=%d offroad=%d min_clear=%.3f last=%s", b.committed, b.t_stopped_before_apex, b.stop_gap, m.collided, m.offroad, m.min_clear, b.last_reason.c_str()));
  }
  // (R3.1d) 3차로 중앙 차로 갈림 (실차 run80_20261212_003813 트랙 형상 [가정 치수]): 꼭짓점 기둥(LiDAR 만) + 점선쌍 사이 V + 표지판
  //   기대: 점선쌍 거부 없이 V 확정, 장애물 미션 미진입, 선택 차로로 분기(섬 침범·외곽 이탈 없음), 합류 후 원호 고착 없이 완주
  // (R3.1e) 깔때기 합류 (실차 run80_20261212_023723 형상 [가정 치수]: 섬 길이 약 1.8 m, 합류부에서 외곽선이 fun_L 동안 안쪽으로 꺾여 1차로)
  //   기대: 진입 후 같은 외곽선 추종, 섬 구간 조기 종료 없음, 합류 후 일반 주행 복귀, 원호 고착·이탈 없음
  //   조기 종료 기준: 종료 위치 >= 섬 끝 - .70 m (시야 기반 종료의 한계 = BEV 근거리 .45 m + 다리 최소 길이 .25 m 안쪽에서만 섬 끝 미관측 허용)
  for (int fun : {0, 1}) for (char sg : {'A', 'B'}) {
    std::string ns = std::string(fun ? "branch3_funnel_" : "branch3_center_split_") + sg; const char* n = ns.c_str();
    if (!want(n)) continue;
    Road r; r.build({{24, 0}}); r.isl_s0 = 7.0;
    if (fun) { r.isl_par = 1.2; r.fun_L = .8; }   // [가정] 최대 꺾임 약 44도 (실차 시야 내 관측 약 40도 이상). fun_L .6(약 52도)은 추종 지연으로 외곽 이탈 (R3.1e 결과 문서)
    const double merge0 = r.isl_s0 + r.isl_div + r.isl_par;
    Options o = vo; o.fork_s = r.isl_s0; o.fork_sign = sg; o.sign_ds = -.9; o.s_end = r.isl_end() + 3; o.t_max = 60;
    o.boxes = {{r.isl_s0 - 3, 0., .035, .035, false, true}};
    Metrics m; BranchTrace b{}; int arc_after = 0; double lat_mid = kNaN, max_lat_after = 0, exit_s = kNaN;
    m = run(r, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry&, const Pose2& pose) {
      Projection pr = r.proj({pose.x, pose.y});
      if (p.path_mode == "BRANCH:committed") b.committed = true;
      if (b.committed && p.path_mode == "BRANCH:exit" && !std::isfinite(exit_s)) exit_s = pr.station;
      if (b.committed && p.path_mode == "LANE") b.exited = true;
      if (p.path_mode == "OBSTACLE") b.obstacle = true;
      if (b.modes.find(p.path_mode) == std::string::npos) b.modes += p.path_mode + " ";
      if (p.reason.rfind("fork_rejected", 0) == 0 && b.last_reason.find(p.reason) == std::string::npos) b.last_reason += p.reason + " ";
      if (std::abs(pr.station - (r.isl_s0 + 1.0)) < .05) lat_mid = pr.lateral;
      if (pr.station > r.isl_end() + (fun ? r.fun_L : 0.)) { if (std::strcmp(p.source, "arc") == 0) ++arc_after; double bd = kInf; for (double l : r.lanes_at(pr.station)) bd = std::min(bd, std::abs(pr.lateral - l)); max_lat_after = std::max(max_lat_after, bd); }
    });
    bool side = sg == 'A' ? lat_mid > .30 : lat_mid < -.30;
    check(n, b.committed && b.exited && exit_s >= r.isl_end() - .70 && side && !b.obstacle && m.reached && !m.offroad && !m.collided && arc_after == 0 && max_lat_after <= .10,
          fmt("committed=%d exited=%d exit_s=%.2f(merge %.2f tip %.2f) lat_mid=%.3f obstacle=%d reached=%d offroad=%d collided=%d min_clear=%.3f arc_after_merge=%d lat_err_after=%.3f modes=%s rej=%s",
              b.committed, b.exited, exit_s, merge0, r.isl_end(), lat_mid, b.obstacle, m.reached, m.offroad, m.collided, m.min_clear, arc_after, max_lat_after, b.modes.c_str(), b.last_reason.c_str()));
  }
  // ---------- 7b. (R3.1h) 3차로 섬: 장애물·A/B·섬 동시 판단 (목표 차로 변경 / 오검출 순서 / 섬 경계 유실 / 꼭짓점 이후 반대 표지 / 거리 부족) ----------
  //   공통 판정: 외곽·섬 침범 없음(offroad), 무충돌, 섬 구간에서 반대편 횡단 없음. 통과 기대 시험은 목표 쪽(lat_mid) 통과 + 완주.
  //   [가정] 표지판 검출 거리·오검출 구간은 시험 조건 (실차 검출 분포 아님)
  {
    struct IslCase { const char* name; char sg; double y0, sign_ds, sign_x1, flip0, flip1, hide0, hide1; bool expect_pass; };
    const double S0 = 7.0;   // 꼭짓점 station
    std::vector<IslCase> cs = {
      {"isl_lane2_A", 'A', -.52, -2.5, 2.0, 1e9, -1, 1e9, -1, true},                       // 2차로 이동 (우측 차로 -> 섬 좌측)
      {"isl_lane2_B", 'B', .52, -2.5, 2.0, 1e9, -1, 1e9, -1, true},
      {"isl_lane2_late_A", 'A', -.52, -.9, .9, 1e9, -1, 1e9, -1, false},                   // 거리 부족 가능: 통과 또는 꼭짓점 전 정지 (반대편 진입 금지)
      {"isl_ab_wrong_first_A", 'A', 0., -2.5, 2.0, S0 - 4.5 - .2, S0 - 4.5 + .5, 1e9, -1, true},   // 오검출(B) 먼저 .5 m -> 이후 A
      {"isl_ab_wrong_first_lane2_A", 'A', -.52, -2.5, 2.0, S0 - 4.5 - .2, S0 - 4.5 + .5, 1e9, -1, true},
      {"isl_hide_A", 'A', 0., -.9, .9, 1e9, -1, S0 - .2, S0 + 1.2, true},                   // 섬 경계 부분 유실 (꼭짓점 직후 1.4 m 미관측)
      {"isl_hide_lane2_A", 'A', -.52, -2.5, 2.0, 1e9, -1, S0 - .2, S0 + 1.2, true},
      {"isl_flip_after_apex_A", 'A', 0., .3, 2.0, S0 - .6, S0 + 2.0, 1e9, -1, true},       // 꼭짓점 직전·이후 반대 표지(B) -> 횡단 금지
    };
    for (auto& k : cs) {
      if (!want(k.name)) continue;
      Road r; r.build({{24, 0}}); r.isl_s0 = S0;
      Options o = vo; o.fork_s = r.isl_s0; o.fork_sign = k.sg; o.sign_ds = k.sign_ds; o.sign_x1 = k.sign_x1; o.y0 = k.y0;
      o.sign_flip_s0 = k.flip0; o.sign_flip_s1 = k.flip1; o.isl_hide_s0 = k.hide0; o.isl_hide_s1 = k.hide1;
      o.s_end = r.isl_end() + 3; o.t_max = 60; o.lane_colors = true;
      o.boxes = {{r.isl_s0 - 3, 0., .035, .035, false, true}};
      Metrics m; BranchTrace b{}; double lat_mid = kNaN, lo = kInf, hi = -kInf, stop_s = kNaN, s_start = kNaN;
      auto pose_moved = [&](double st) { if (!std::isfinite(s_start)) s_start = st; return st - s_start > .3; };
      m = run(r, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
        Projection pr = r.proj({pose.x, pose.y});
        if (p.path_mode == "BRANCH:committed") b.committed = true;
        if (p.path_mode.rfind("OBSTACLE", 0) == 0) b.obstacle = true;
        if (b.modes.find(p.path_mode) == std::string::npos) b.modes += p.path_mode + " ";
        if (std::abs(pr.station - (r.isl_s0 + 1.0)) < .05) lat_mid = pr.lateral;
        if (r.isl(pr.station) > 0) { lo = std::min(lo, pr.lateral); hi = std::max(hi, pr.lateral); }
        if (pose_moved(pr.station) && c.v_target <= 0 && !std::isfinite(stop_s)) stop_s = pr.station;
      });
      const bool crossed = lo < 0 && hi > 0;   // 섬 구간 안에서 섬 양쪽을 모두 지남
      const bool side = k.sg == 'A' ? lat_mid > .30 : lat_mid < -.30;
      const bool wrong = k.sg == 'A' ? lat_mid < -.30 : lat_mid > .30;
      const bool safe = !m.offroad && !m.collided && !crossed && !wrong;
      const bool ok = k.expect_pass ? safe && side && m.reached : safe && ((side && m.reached) || (!m.reached && m.stopped_t > 0 && !(hi > -kInf)));
      check(k.name, ok, fmt("lat_mid=%.3f reached=%d offroad=%d collided=%d crossed=%d stopped=%d stop_s=%.2f min_clear=%.3f modes=%s",
                            lat_mid, m.reached, m.offroad, m.collided, crossed, m.stopped_t > 0, stop_s, m.min_clear, b.modes.c_str()));
    }
  }
  // ---------- 7c. (R3.1i) 합류 인계: 인계 경로(현재 합류 경로 -> 차선 추종 후보 연결) 확보 시 TrajectoryPlanner 승인 후 LANE ----------
  //   깔때기 합류(B/A 차로 중심 횡 .52 m -> 1차로 중심: 합류 시작 시 큰 횡편차) / 합류 직후 90도 코너(반경 1.2 m, 깔때기 끝 + gap) / 합류 중 한쪽 경계선 유실
  //   공통 판정: LANE 전환, 완주, 외곽·섬 침범·충돌 없음, 경로 없음(arbiter none) 0, 출발 후 정지 없음,
  //   합류 단계 시작 ~ 코너 원호 고정 전 조향명령 곡률 1틱 변화 <= .40 1/m [가정: 기존 회피 시험 최대 .39 수준], 직선 합류 후 횡오차 <= .10 m.
  //   코너 원호 고정 이후(기존 코너 알고리즘 구간)는 침범·정지 판정만 하고 조향 변화·횡오차는 기록 (합류 직후 횡이동 중 원호 고정 시 기존 원호 승인 규칙으로 조향 단차 발생, 결과 문서 참조)
  //   [가정 치수] 합성 형상이며 실차 형상 아님
  {
    //   hide: 유실 경계선(+1 왼쪽 / -1 오른쪽 바깥 경계), h0/h1: 유실 station 구간. gap: 깔때기 끝 -> 코너 시작 [m]
    struct MergeCase { const char* name; char sg; int corner; double gap; int hide; double h0, h1; };
    const MergeCase cases[] = {{"merge_offset_B", 'B', 0, 0, 0, 0, 0}, {"merge_offset_A", 'A', 0, 0, 0, 0, 0},
                               {"merge_corner_B_right", 'B', -1, .8, 0, 0, 0}, {"merge_corner_B_left", 'B', 1, .8, 0, 0, 0},
                               {"merge_corner_A_left", 'A', 1, .8, 0, 0, 0}, {"merge_corner_A_right", 'A', -1, .8, 0, 0, 0},
                               {"merge_line_loss_B", 'B', 0, 0, 1, 8.9, 9.9}, {"merge_line_loss_A", 'A', 0, 0, -1, 8.9, 9.9},           // 합류 단계 진입 전후 안쪽(섬 쪽) 경계 유실
                               {"merge_line_loss_corner_B", 'B', -1, .8, -1, 9.7, 10.9}};   // 220116 형상: 합류 후 코너 안쪽(오른쪽) 선 유실 (원호 고정 후)
    for (const MergeCase& k : cases) {
      if (!want(k.name)) continue;
      const double S0 = 7.0, Sc = S0 + .30 + 1.2 + .8 + k.gap, R = 1.2;
      Road rd; if (k.corner) rd.build({{Sc, 0}, {R * kPi / 2, k.corner / R}, {8, 0}}); else rd.build({{24, 0}});   // station 0 = 시작점 (코너 시작 station = Sc)
      rd.isl_s0 = S0; rd.isl_par = 1.2; rd.fun_L = .8;
      const double s_corner_end = Sc + R * kPi / 2;
      Options o = vo; o.fork_s = S0; o.fork_sign = k.sg; o.sign_ds = -.9; o.t_max = 70; o.lane_colors = true;
      o.s_end = k.corner ? s_corner_end + 2.5 : rd.isl_end() + 3;
      o.boxes = {{S0 - 3, 0., .035, .035, false, true}};
      if (k.hide) { o.side_hide = k.hide; o.side_hide_s0 = k.h0; o.side_hide_s1 = k.h1; }
      Metrics m; BranchTrace b{}; double hand_s = kNaN, stop_s = kNaN, s_start = kNaN, lat_after = 0, dk = 0, dk_s = kNaN, dk_arc = 0, lat_s = kNaN, k_last = kNaN, lock_s = kNaN; int none_ticks = 0; bool merge = false;
      m = run(rd, base(), o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
        Projection pr = rd.proj({pose.x, pose.y});
        if (!std::isfinite(s_start)) s_start = pr.station;
        if (p.path_mode == "BRANCH:committed") b.committed = true;
        if (b.committed && p.path_mode == "LANE") { b.exited = true; if (!std::isfinite(hand_s)) hand_s = pr.station; }
        if (p.path_mode == "BRANCH:exit") merge = true;
        if (merge && !std::isfinite(lock_s) && (p.corner_status == "locked" || p.corner_status == "live")) lock_s = pr.station;
        const double ddk = std::isfinite(k_last) && c.speed > .05 ? std::abs(c.k_cmd - k_last) : 0.;
        if (merge && !std::isfinite(lock_s) && ddk > dk) { dk = ddk; dk_s = pr.station; }
        if (std::isfinite(lock_s)) dk_arc = std::max(dk_arc, ddk);
        k_last = c.k_cmd;
        if (b.modes.find(p.path_mode) == std::string::npos) b.modes += p.path_mode + " ";
        if (pr.station - s_start > .3 && p.path_mode != "WAIT_START" && std::strcmp(p.arbiter, "none") == 0) ++none_ticks;
        if (pr.station - s_start > .3 && c.v_target <= 0 && !std::isfinite(stop_s) && pr.station < o.s_end - .05) stop_s = pr.station;
        const double after0 = k.corner ? Sc + .6 : rd.isl_end() + rd.fun_L + .4;   // 코너 진입 .6 m 이후(원호 수렴) / 합류 후 직선
        if (pr.station > after0 && pr.station < o.s_end && std::abs(pr.lateral) > lat_after) { lat_after = std::abs(pr.lateral); lat_s = pr.station; }
      });
      const bool ok = b.committed && b.exited && m.reached && !m.offroad && !m.collided && none_ticks == 0 && !std::isfinite(stop_s) && dk <= .40 && (k.corner || lat_after <= .10);
      check(k.name, ok, fmt("committed=%d exited=%d hand_s=%.2f(merge %.2f funnel_end %.2f) reached=%d offroad=%d collided=%d none=%d stop_s=%.2f merge_dk=%.2f@%.2f arc_lock=%.2f arc_dk=%.2f lat_after=%.3f@%.2f(corner %.2f) min_clear=%.3f modes=%s",
                            b.committed, b.exited, hand_s, S0 + .30 + 1.2, S0 + .30 + 1.2 + .8, m.reached, m.offroad, m.collided, none_ticks, stop_s, dk, dk_s, lock_s, dk_arc, lat_after, lat_s, k.corner ? Sc : kNaN, m.min_clear, b.modes.c_str()));
    }
  }
#ifdef HAVE_FORK
  // ---------- 8. 단위: 점선쌍 / 장애물 장면 / 카메라-LiDAR 매칭 ----------
  {
    auto seg = [](double y, double x0 = .5, double x1 = 1.6) { Polyline p; for (double x = x0; x <= x1; x += .02) p.push_back({x, y}); return p; };
    std::vector<ObservedLine> three{{'Y', seg(.78)}, {'D', seg(.26)}, {'D', seg(-.26)}, {'Y', seg(-.78)}};
    std::vector<ObservedLine> one{{'Y', seg(.26)}, {'Y', seg(-.26)}};
    std::vector<ObservedLine> skew{{'D', seg(.26)}, {'D', [] { Polyline p; for (double x = .5; x <= 1.6; x += .02) p.push_back({x, -.26 - .3 * (x - .5)}); return p; }()}};
    check("unit: dash pair (3-lane road)", dash_pair(three, .52));
    check("unit: no dash pair (yellow only)", !dash_pair(one, .52));
    check("unit: no dash pair (non-parallel)", !dash_pair(skew, .52));
    std::vector<Detection> d1{{"obstacle", .8, 1.0, .1, 0}}, d2{{"obstacle", .8, 2.0, .5, 0}, {"obstacle", .8, 2.4, -.5, 0}}, d3{{"obstacle", .5, 1.0, .1, 0}}, d4{{"obstacle", .8, 2.0, .5, 0}};
    check("unit: obstacle scene (near)", obstacle_scene(d1, 0, .3));
    check("unit: obstacle scene (two boxes)", obstacle_scene(d2, 0, .3));
    check("unit: no scene (low conf)", !obstacle_scene(d3, 0, .3));
    check("unit: no scene (single far)", !obstacle_scene(d4, 0, .3));
    Polyline pts; for (double y = -.08; y <= .08; y += .02) pts.push_back({1.0, y});   // 군집 1 (x 1.0)
    for (double y = .52; y <= .66; y += .02) pts.push_back({1.05, y});                  // 군집 2 (x 1.05, y .59)
    std::vector<Detection> m1{{"obstacle", .8, 1.05, .02, 0}}, m2{{"obstacle", .8, 1.0, .30, 0}}, m3{{"obstacle", .8, 2.5, 1.5, 0}}, m4{{"obstacle", .8, 1.0, 0, 0}, {"A_way", .9, 1.0, 0, 0}};
    check("unit: match unique cluster", obstacle_match(pts, m1, .06, .30).matched == 1);
    check("unit: ambiguous between clusters", obstacle_match(pts, m2, .06, .30).matched == 0);
    check("unit: no cluster near detection", obstacle_match(pts, m3, .06, .30).matched == 0);
    check("unit: sign competing for cluster", obstacle_match(pts, m4, .06, .30).matched == 0);
  }
#endif
  // ---------- 9. 단위 (R3.1f): exit_pair_evidence 근거리(코너 출구) / 전방(갈림길 종료) ----------
  //   실차 run80_20261212_035611 58.1 s 형상 [근사]: 합류 후 차선쌍이 x 1.17 m 부터 관측, 중앙 y .45 (차로가 왼쪽으로 이동), 폭 .44
  {
    auto seg = [](double y, double x0, double x1) { Polyline p; for (double x = x0; x <= x1 + 1e-9; x += .02) p.push_back({x, y}); return p; };
    Polyline L = seg(.67, 1.17, 1.78), R = seg(.23, 1.17, 1.78), C = seg(.45, 1.17, 1.78);
    check("unit: far pair rejected (corner exit)", exit_pair_evidence(&L, &R, C, .52).empty());
    check("unit: far pair accepted (branch exit)", !exit_pair_evidence(&L, &R, C, .52, false).empty());
    Polyline Rw = seg(-.30, 1.17, 1.78), Cw = seg(.185, 1.17, 1.78);   // 폭 .97: 차로폭 범위 밖
    check("unit: far pair width check kept", exit_pair_evidence(&L, &Rw, Cw, .52, false).empty());
    Polyline Ls = seg(.67, 1.17, 1.40), Rs = seg(.23, 1.17, 1.40), Cs = seg(.45, 1.17, 1.40);   // 공통 관측 .23 m < .30
    check("unit: far pair common length kept", exit_pair_evidence(&Ls, &Rs, Cs, .52, false).empty());
    Polyline Ln = seg(.26, .45, 1.6), Rn = seg(-.26, .45, 1.6), Cn = seg(0., .45, 1.6);
    check("unit: near pair accepted (corner exit)", !exit_pair_evidence(&Ln, &Rn, Cn, .52).empty());
  }
  std::printf("TOTAL FAIL = %d\n", fails);
  return fails ? 1 : 0;
}
