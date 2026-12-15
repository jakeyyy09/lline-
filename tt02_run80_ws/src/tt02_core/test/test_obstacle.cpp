#include <numeric>
// 장애물 회피 폐루프 (DriveCore 전체 경유, 합성 시뮬레이션, 실차 아님).
// R2-B: 기존 test_avoid.cpp(미션·계획기를 시험 안에서 따로 조립한 중복 실행 경로)를 실주행 코드(DriveCore)로 대체.
// 직선·곡선 3차로(폭 0.52 m, 경계 ±0.78 m) + 사각 장애물. 인식 모사·지연은 sim_world.hpp.
// R2-E: 곡선 도로 장애물, 차선 프레임 잡음, 오도메트리 자세 오차, 스캔 시각 오차, 흰 점선 미관측, 미션 진입 횟수(진입·종료 판정 일치), 중앙 통로 통과.
#include <cstring>
#include <functional>
#include "sim_world.hpp"
using namespace sim;

struct Passage { double s = -1, lo = 0, hi = 0; };   // 이 station 통과 시 횡위치 범위 (중앙 통로 통과 확인)
struct Scenario {
  const char* name; std::vector<Box> boxes; bool expect_pass; double x_end; double y0 = 0;
  int max_entries = 99;                                   // OBSTACLE 미션 진입 허용 횟수 (진입 직후 종료·재진입 반복 검출)
  std::function<void(Options&)> setup = nullptr;          // 측정 오차 등
  std::vector<std::pair<double, double>> segs = {};       // 도로 (길이, 곡률). 비면 직선
  std::vector<std::pair<double, double>> sd = {};         // 장애물 (station, 횡위치) - 곡선 도로용 (boxes 대신, 크기 .15)
  Passage pass = {};
};
static void noise_lane(Options& o) { o.lane_noise = .02; o.lane_noise_h = .02; o.lane_jitter = .005; }
static void noise_pose(Options& o) { o.yaw_drift = .02; o.k_scale_err = .05; o.odo_scale = 1.03; }
static void noise_all(Options& o) { noise_lane(o); noise_pose(o); o.scan_stamp_err = .03; }
static int fails = 0;
// (R3.1j) 234411 배치 근사: F = 중앙 상자 앞면 x (자차 시작 x=0). Box{cx, cy, 깊이 lx, 폭 ly}
static std::vector<Box> layout234411(double F) {
  return {{F - .59 + .15, -.51, .30, .30},   // 오른쪽 차로 근접 상자 (앞면 s .66 / d -.36~-.65 실측)
          {F + .125, .035, .25, .30},        // 중앙 상자 (앞면 s 1.25 / d -.11~.18 실측)
          {F + .61 + .125, .69, .25, .30},   // 왼쪽 차로 상자 (앞면 s 1.86 / d .54~ 실측)
          {F + .61 + .125, -.47, .25, .30}}; // 오른쪽 차로 상자 (앞면 s 1.86 / d -.32~-.56 실측)
}
// (R3.1j) 같은 배치를 우 90° 코너(k -.8) 출구 뒤 직선(진행 방향 -y)에 둠: Fs = 중앙 상자 앞면 station. 상자 축 정렬 (폭 -> x, 깊이 -> y)
static std::vector<Box> layout234411_corner(const Road& r, double Fs) {
  std::vector<Box> out;
  for (auto [ds, d, dep, w] : std::vector<std::array<double, 4>>{{-.59 + .15, -.51, .30, .30}, {.125, .035, .25, .30}, {.61 + .125, .69, .25, .30}, {.61 + .125, -.47, .25, .30}}) {
    Vec2 q = r.at(Fs + ds, d); out.push_back({q.x, q.y, w, dep}); }
  return out;
}

int main(int argc, char** argv) {
  std::vector<Scenario> sc = {
    {"single_center", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1},
    {"single_offset_right", {{3.0, -.15, .15, .2}}, true, 6.0, 0, 1},
    // Run78A 기록 근사 배치 [추정값, docs/ANALYSIS_Run78A.md §6]: O1 (1.19,-0.21) 진입 시, 이후 전방좌 O2 (d≈0, 폭 0.33), 전방우 O3 (d≈-0.85, 폭 0.27)
    {"run78a_like", {{3.19, -.21, .15, .15}, {4.4, 0., .15, .33}, {4.1, -.85, .15, .27}}, true, 7.0},
    // Run78A 실패 시점(65 s) 상태 근사 [추정값]: 자차 우측 이동 후 정지(d=-0.40), 좌근접 O1, 전방좌 O2 (폭0.33), 전방우 O3 (폭0.27)
    {"run78a_fail_state", {{.2 + .075, -.22 + .075, .15, .15}, {1.4 + .075, .0, .15, .33}, {1.1 + .075, -.85, .15, .27}}, true, 4.0, -.40, 99, nullptr, {}, {}, {4.475, -.70, -.20}},
    {"staggered_3", {{3.0, 0., .15, .2}, {4.8, -.52, .15, .2}, {6.6, .52, .15, .2}}, true, 9.0},
    {"all_lanes_blocked", {{3.0, .52, .15, .45}, {3.0, 0., .15, .45}, {3.0, -.52, .15, .45}}, false, 6.0},
    {"narrow_gaps_only", {{3.0, .45, .15, .5}, {3.0, -.10, .15, .42}, {3.0, -.62, .15, .32}}, false, 6.0},
    // ---- R2-E 추가 ----
    {"curve_left_obstacle", {}, true, 8.0, 0, 1, nullptr, {{4, 0}, {3.0, .45}, {7, 0}}, {{5.6, 0.}}},
    {"curve_right_obstacle", {}, true, 8.0, 0, 1, nullptr, {{4, 0}, {3.0, -.45}, {7, 0}}, {{5.6, 0.}}},
    {"noise_lane_single", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, noise_lane},
    {"noise_pose_single", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, noise_pose},
    {"scan_skew_single", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { o.scan_stamp_err = .05; }},
    {"dash_hidden_single", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { o.hide_dash_s1 = 1e9; }},
    // (R4.1) 흰 점선만 관측 (노란 외곽선 전 구간 미관측): 점선 너머 한 차로 폭까지만 도로, 외곽 추정 경계 안에서 회피
    {"dashed_only_single", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { o.hide_yellow_s0 = -1e9; o.hide_yellow_s1 = 1e9; }},
    {"dashed_only_pose_noise", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { o.hide_yellow_s0 = -1e9; o.hide_yellow_s1 = 1e9; noise_pose(o); }},
    {"run78a_like_noisy", {{3.19, -.21, .15, .15}, {4.4, 0., .15, .33}, {4.1, -.85, .15, .27}}, true, 7.0, 0, 99, noise_all},
    {"run78a_fail_state_noisy", {{.2 + .075, -.22 + .075, .15, .15}, {1.4 + .075, .0, .15, .33}, {1.1 + .075, -.85, .15, .27}}, true, 4.0, -.40, 99, noise_all, {}, {}, {4.475, -.70, -.20}},
    {"curve_left_noisy", {}, true, 8.0, 0, 1, noise_all, {{4, 0}, {3.0, .45}, {7, 0}}, {{5.6, 0.}}},
    // ---- R3-6 추가: 기존 경로 유지 중 그 경로 위(우측 차로 station 7.0)에 장애물 출현 (t=6.0 s, 자차 station≈5.0) -> 지연 없는 재계획·정지 ----
    // ---- R3.1 추가: 우코너(k .8, 62°) 출구 0.85 m 뒤 장애물 (실차 run80_20261211_202026 형상 단순화). 회귀용:
    //      시뮬레이터 차선 모델은 확폭부 중심선 오차를 재현하지 않으므로 수정 전에도 통과 (결함 재현은 test_path_block·replay80)
    {"corner_exit_right_obstacle", {}, true, 9.0, 0, 1, nullptr, {{3, 0}, {1.35, -.8}, {9, 0}}, {{5.20, .05}, {5.20, -.08}}},
    // ---- R3.1g 추가: 진입 직후 카메라 obstacle 검출 중단 (매칭 기억 유지 -> 조기 종료·재진입 없이 회피 완주) ----
    {"cam_lost_after_entry", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { o.obstacle_cam_x1 = 1.5; }},
    {"cam_lost_after_entry_noisy", {{3.0, 0., .15, .15}}, true, 6.0, 0, 1, [](Options& o) { noise_all(o); o.obstacle_cam_x1 = 1.5; }},
    // ---- R3.1g 추가: 카메라 미검출 장애물(LiDAR 만) -> 회피 미션 미진입, 기존 감속·안전 정지로 무충돌 정지 ----
    {"lidar_only_unconfirmed", {{3.0, 0., .15, .15, false, true}}, false, 6.0, 0, 0},
    // ---- R3.1h 추가: 대상 기억 = 진입 전용(종료 조건 아님). 회피 중 센서 공백에서 복귀(인계)가 안전한지 ----
    //      scan_blind: 대상 옆(t 8.0 s, x≈2.5)부터 스캔은 오지만 반사 없음 + 카메라 미검출 / scan_drop: 같은 시점부터 스캔 중단
    //      기대: 빈 스캔으로 복귀하지 않음(진입 1회 유지), SafetySupervisor scan_invalid 정지, 무충돌
    {"blind_beside_target", {{3.0, 0., .15, .15}}, false, 6.0, 0, 1, [](Options& o) { o.obstacle_cam_x1 = 1.5; o.scan_blind_t = 8.0; }},
    {"scan_drop_beside_target", {{3.0, 0., .15, .15}}, false, 6.0, 0, 1, [](Options& o) { o.obstacle_cam_x1 = 1.5; o.scan_drop = true; o.scan_drop_t = 8.0; }},
    {"popup_on_kept_path", {{3.0, 0., .15, .15}}, true, 6.0, 0, 99, [](Options& o) { o.popup_t = 6.0; o.popup = {4.0, -.52, .15, .15}; }},
    // ---- R3.1j 추가: 실차 run80_20261214_234411 첫 장애물 배치 근사 [LiDAR 면 위치 실측, 상자 깊이 .25·폭 .30 가정] ----
    //      횡단보도 정지(정지 출발) 후 3.45 m 앞 중앙 상자 앞면. 오른쪽 차로 상자(앞면 -.59), 왼쪽·오른쪽 차로 상자(앞면 +.61).
    //      통과 통로 = 중앙 상자 왼쪽(d .19) ~ 왼쪽 상자 오른쪽(d .54) 약 .35 m. 통과 확인 = 중앙 상자 옆(앞면 +.125)에서 d .27~.45 (왼쪽 통과).
//      초기 횡위치·방위(곡선 탈출 상태 모사) 변형. 정지 출발 -> 실제 주행 속도·조향 상태로 폐루프
    {"servo_delay_60ms", layout234411(3.45), true, 8.5, 0, 1, [](Options& o){ o.servo_delay_ticks=3; }, {}, {}, {6.575,.27,.45}},
    {"servo_play", layout234411(3.45), true, 8.5, 0, 1, [](Options& o){ o.backlash=.03; }, {}, {}, {6.575,.27,.45}},
    {"servo_gain_left", layout234411(3.45), true, 8.5, 0, 1, [](Options& o){ o.asymmetry=.05; }, {}, {}, {6.575,.27,.45}},
    {"servo_gain_right", layout234411(3.45), true, 8.5, 0, 1, [](Options& o){ o.asymmetry=-.05; }, {}, {}, {6.575,.27,.45}},
    {"servo_combined", layout234411(3.45), true, 8.5, 0, 1, [](Options& o){
        o.servo_delay_ticks=3; o.backlash=.03; o.asymmetry=.05; }, {}, {}, {6.575,.27,.45}},
    {"run234411_like", layout234411(3.45), true, 8.5, 0, 1, nullptr, {}, {}, {3 + 3.45 + .125, .27, .45}},
    {"run234411_yaw_left", layout234411(3.45), true, 8.5, -.30, 1, [](Options& o) { o.yaw0 = .30; }, {}, {}, {3 + 3.45 + .125, .27, .45}},
    {"run234411_yaw_right", layout234411(3.45), true, 8.5, .10, 1, [](Options& o) { o.yaw0 = -.20; }, {}, {}, {3 + 3.45 + .125, .27, .45}},
    {"run234411_noisy", layout234411(3.45), true, 8.5, -.30, 1, [](Options& o) { noise_all(o); o.yaw0 = .30; }, {}, {}, {3 + 3.45 + .125, .27, .45}},
    // 출발 직후 근접 (중앙 상자 앞면 2.2 m, 실차 기록의 0.5 m/s 진행 중 확인 위치보다 짧은 준비 거리)
    // 실차와 같은 진입: 횡단보도 정지 출발 -> .6 m 뒤 우 90° 코너(k -.8) -> 코너 끝 1.2 / 1.6 m 뒤 중앙 상자 앞면 (실차 1.2 m, 조향 -0.8 유지 상태로 접근)
    //   R4.0은 1.2 m에서도 무충돌 통과, 지정 위치, 차로 정렬까지 요구.
    {"flare_short_entry", {}, true, 0, 0, 1, nullptr, {{3.6, 0}, {1.963, -.8}, {8, 0}}, {}, {7.60, .27, .64}},
    {"flare_after_corner", {}, true, 0, 0, 1, nullptr, {{5.6, 0}, {1.963, -.8}, {8, 0}}, {}, {9.60, .27, .64}},
    {"flare_straight", {}, true, 0, 0, 1, nullptr, {{16, 0}}, {}, {7.60, .27, .64}},
    // ---- R4.0i 추가: 1->3차로 확장 후 왼쪽 차로 상자가 왼쪽 노란선을 가림 (실차 083931 형상 근사 [가정 치수]) ----
    //      확장부 상자 3개(flare_straight)를 왼쪽 차로로 통과한 뒤, 왼쪽 차로 상자(s 10.2, d .50)와 오른쪽 차로 상자(s 10.9, d -.45)
    //      사이 중앙 차로로 통과(도착 = 무충돌 통과). 상자 뒤 도색은 카메라에 안 보임(occlude). 통과 확인 = 확장부 첫 상자 왼쪽
    {"flare_occluded_left", {}, true, 0, 0, 99, [](Options& o) {
        o.occlude = true; o.boxes.push_back({10.2 - 3, .50, .25, .30}); o.boxes.push_back({10.9 - 3, -.45, .25, .30}); o.s_end = 12.5; },
     {{16, 0}}, {}, {7.60, .27, .64}},
    // ---- R4.0i 추가: 실제 도로 축소 (3차로 -> 1차로, s 6.4~7.05). 중앙 상자(s 5.0) 회피 후 축소 전 1차로로 복귀, 가림 포함 ----
    {"shrink_after_avoid", {{5.0 - 3, 0., .25, .30}}, true, 9.0, 0, 99, [](Options& o) { o.occlude = true; }, {}, {}, {7.3, -.17, .17}},
    {"run234411_corner_1.2", {}, true, 0, 0, 1, nullptr, {{3.6, 0}, {1.963, -.8}, {6, 0}}, {}, {3.6 + 1.963 + 1.2 + .125, .27, .45}},
    {"run234411_corner_1.6", {}, true, 0, 0, 1, nullptr, {{3.6, 0}, {1.963, -.8}, {6, 0}}, {}, {3.6 + 1.963 + 1.6 + .125, .27, .45}},
    {"run234411_short", layout234411(2.2), true, 7.5, -.15, 1, [](Options& o) { o.yaw0 = .25; }, {}, {}, {3 + 2.2 + .125, .27, .45}},
  };
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (auto& s : sc) {
    if (only && std::strcmp(only, s.name)) continue;
    Road r; if (s.segs.empty()) r.build({{s.x_end + 8, 0}}); else r.build(s.segs);
    Options o; o.verbose = only != nullptr; o.boxes = s.boxes; o.y0 = s.y0; o.s_end = s.x_end + 3; o.t_max = 45; o.lane_colors = true;
    for (auto [st, d] : s.sd) { Vec2 q = r.at(st, d); o.boxes.push_back({q.x, q.y, .15, .15}); }
    if (!std::strncmp(s.name, "run234411_corner", 16)) { const double Fs = s.pass.s - .125; o.boxes = layout234411_corner(r, Fs); o.s_end = Fs + 3.0; }
    if (!std::strncmp(s.name, "flare_", 6)) {
      double shift = s.pass.s - 7.6;
      r.flare = 3.6 + 1.963 + shift;
      // One centre box, then adjacent centre/right boxes. Dimensions assumed.
      for (auto [st, d] : std::vector<std::pair<double, double>>{{7.6, 0}, {8.8, -.12}, {8.8, -.47}}) {
        Vec2 q = r.at(st + shift, d);
        o.boxes.push_back({q.x, q.y, s.segs.size() > 1 ? .30 : .25, s.segs.size() > 1 ? .25 : .30});
      }
      o.s_end = 11. + shift;
    }
    if (!std::strncmp(s.name, "shrink_", 7)) r.narrow = 6.4;
    if (s.setup) s.setup(o);
    int entries = 0; double pass_lat = kNaN; std::string prev_mode;
    DriveConfig cfg; cfg.mission.v_cruise = .5;
    int approvals = 0, no_path = 0; uint32_t last_seq = 0; double max_k = 0, last_t = -1;
    auto m = run(r, cfg, o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2& pose) {
      max_k = std::max(max_k, std::abs(c.k_cmd));
      if (p.path_mode == "OBSTACLE" && prev_mode != "OBSTACLE" && p.t != last_t) ++entries;
      if (p.t != last_t) prev_mode = p.path_mode;
      if (s.pass.s > 0) { Projection pr = r.proj({pose.x, pose.y}); if (std::abs(pr.station - s.pass.s) < .03) pass_lat = pr.lateral; }
      if (p.path_mode != "OBSTACLE" || p.t == last_t) return;   // 계획 주기(20 Hz)당 1회 집계
      last_t = p.t;
      if (!p.path_ok || p.cap_source == "avoid_no_path") ++no_path;
      if (p.path_seq != last_seq && std::strcmp(p.source, "avoid") == 0) { ++approvals; last_seq = p.path_seq; }
    });
    Projection pe = r.proj({m.end.x, m.end.y}); double bd = kInf; for (double l : r.lanes) bd = std::min(bd, std::abs(pe.lateral - l));
    bool aligned = m.reached && bd < .05 && std::abs(wrap(m.end.yaw - pe.heading)) < .06;
    bool passage = s.pass.s < 0 || (pass_lat >= s.pass.lo && pass_lat <= s.pass.hi);
    bool ok = s.expect_pass ? (m.reached && !m.collided && !m.offroad && aligned && entries <= s.max_entries && passage) : (!m.collided && !m.reached && m.stopped_t > 0 && entries <= s.max_entries);
    if (o.popup_t >= 0) {   // 출현 후 기존 경로 유지 중단(재계획·정지)까지 스캔 1주기(.10 s) + 계획 1주기(.05 s) 이내
      ok = ok && m.popup_resp >= 0 && m.popup_resp <= .15 + 1e-9;
      std::printf("  popup_response=%.3f s (기준 <= 0.15 s)\n", m.popup_resp);
    }
    std::printf("%-24s %s | entries=%d pass_lat=%.2f reached=%d collided=%d offroad=%d aligned=%d min_clear=%.3f end=(%.2f,%.3f,%.1fdeg) avoid_path_approvals=%d no_path_plan_ticks=%d brakes=%d max|k_cmd|=%.2f g2=%d kept=%d max_dk=%.2f tv_k=%.2f/m rej=%d rej_stop=%d g2_kept=%d keeps=%d plan_ms p95=%.2f max=%.2f mean=%.2f\n",
                s.name, ok ? "PASS" : "FAIL", entries, pass_lat, m.reached, m.collided, m.offroad, aligned, m.min_clear, m.end.x, pe.lateral, m.end.yaw * 180 / kPi,
                approvals, no_path, m.brakes, max_k, m.bridges, m.kept, m.max_dk, m.tv_k / std::max(m.dist, 1e-3), m.rejected, m.rejected_stop, m.g2_kept, m.keeps, pct(m.plan_ms, .95), *std::max_element(m.plan_ms.begin(),m.plan_ms.end()), std::accumulate(m.plan_ms.begin(),m.plan_ms.end(),0.)/m.plan_ms.size());
    fails += !ok;
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
