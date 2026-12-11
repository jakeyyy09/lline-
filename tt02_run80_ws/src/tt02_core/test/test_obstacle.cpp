// 장애물 회피 폐루프 (DriveCore 전체 경유, 합성 시뮬레이션, 실차 아님).
// R2-B: 기존 test_avoid.cpp(미션·계획기를 시험 안에서 따로 조립한 중복 실행 경로)를 실주행 코드(DriveCore)로 대체.
// 직선·곡선 3차로(폭 0.52 m, 경계 ±0.78 m) + 사각 장애물. 인식 모사·지연은 sim_world.hpp.
// R2-E: 곡선 도로 장애물, 차선 프레임 잡음, 오도메트리 자세 오차, 스캔 시각 오차, 흰 점선 미관측, 미션 진입 횟수(진입·종료 판정 일치), 중앙 통로 통과.
#include <cstdlib>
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
  bool safe_only = false;                                 // (R3.1c) 경계 배치: 통과 또는 충돌·이탈 없는 정지 모두 허용 (카메라 잡음 시드별 결과가 갈림)
};
static void noise_lane(Options& o) { o.lane_noise = .02; o.lane_noise_h = .02; o.lane_jitter = .005; }
static void noise_pose(Options& o) { o.yaw_drift = .02; o.k_scale_err = .05; o.odo_scale = 1.03; }
static void noise_all(Options& o) { noise_lane(o); noise_pose(o); o.scan_stamp_err = .03; }
static int fails = 0;
static void cam_real(Options& o) { o.cam_x_max = 3.0; o.cam_err_k = .05; o.cam_bias_k = .05; }   // (R3.1c) 카메라 3 m, 위치 잡음 σ 5%·거리, 편향 +5%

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
    {"run78a_like_noisy", {{3.19, -.21, .15, .15}, {4.4, 0., .15, .33}, {4.1, -.85, .15, .27}}, true, 7.0, 0, 99, noise_all},
    {"run78a_fail_state_noisy", {{.2 + .075, -.22 + .075, .15, .15}, {1.4 + .075, .0, .15, .33}, {1.1 + .075, -.85, .15, .27}}, true, 4.0, -.40, 99, noise_all, {}, {}, {4.475, -.70, -.20}},
    {"curve_left_noisy", {}, true, 8.0, 0, 1, noise_all, {{4, 0}, {3.0, .45}, {7, 0}}, {{5.6, 0.}}},
    // ---- R3-6 추가: 기존 경로 유지 중 그 경로 위(우측 차로 station 7.0)에 장애물 출현 (t=6.0 s, 자차 station≈5.0) -> 지연 없는 재계획·정지 ----
    // ---- R3.1 추가: 우코너(k .8, 62°) 출구 0.85 m 뒤 장애물 (실차 run80_20261211_202026 형상 단순화). 회귀용:
    //      시뮬레이터 차선 모델은 확폭부 중심선 오차를 재현하지 않으므로 수정 전에도 통과 (결함 재현은 test_path_block·replay80)
    {"corner_exit_right_obstacle", {}, true, 9.0, 0, 1, nullptr, {{3, 0}, {1.35, -.8}, {9, 0}}, {{5.20, .05}, {5.20, -.08}}},
    // ---- R3.1c 추가: 실차 run80_20261211_223520 형상 단순화 [추정 배치]. 좌측 차로 막힘 -> 상자1(중앙 차로) 우측 회피,
    //      0.96 m 뒤 우측 차로 상자2. 상자는 낮아 LiDAR 는 0.95 m 안에서만 반사, 카메라는 3 m 까지 검출 (위치 잡음 σ 5%·거리, 편향 +5%)
    // 상자 간격 0.96 m(실차 추정): 완전한 LiDAR 관측이면 통과(최소 이격 0.05 m, 여유 없음). 카메라 위치오차로는 통로 판단 불가 -> 충돌 없이 정지가 기대 결과
    {"real_223520_like", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40, false, .95}, {4.21, -.52, .25, .30, false, .95}}, false, 7.0, 0, 99, cam_real},
    // 상자1 은 LiDAR 관측(실차는 약 1 m 에서 관측·회피), 상자2 만 낮음
    //   간격 0.96 m 는 경계 배치: 시드 10개 중 통과 5 (R3.1b 동작 0), 나머지 충돌 없이 정지 -> 안전 조건만 판정
    {"real_223520_b1vis_gap096", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40}, {4.21, -.52, .25, .30, false, .95}}, true, 7.0, 0, 99, cam_real, {}, {}, {7.0, -.30, .30}, true},
    {"real_223520_b1vis_gap136", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40}, {4.61, -.52, .25, .30, false, .95}}, true, 7.0, 0, 99, cam_real, {}, {}, {7.4, -.30, .30}},
    //   두 상자 모두 낮고 간격 1.36 m: 시드 10개 중 통과 2 (R3.1b 동작 0) -> 안전 조건만 판정. 1.76 m 이상은 통과 판정 (시드 10개 중 9)
    {"real_223520_gap136", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40, false, .95}, {4.61, -.52, .25, .30, false, .95}}, true, 7.0, 0, 99, cam_real, {}, {}, {7.4, -.30, .30}, true},
    {"real_223520_gap176", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40, false, .95}, {5.01, -.52, .25, .30, false, .95}}, true, 7.5, 0, 99, cam_real, {}, {}, {7.8, -.30, .30}},
    {"real_223520_gap216", {{3.0, .52, .25, .45}, {3.0, 0., .25, .40, false, .95}, {5.41, -.52, .25, .30, false, .95}}, true, 8.0, 0, 99, cam_real, {}, {}, {8.2, -.30, .30}},
    // ---- R3.1c: 원래 차로 복귀 (상자 통과 후 원래 차로 0 으로 복귀, 강제 아님) — 통과 확인 station 5.2 에서 원래 차로 근처
    {"return_origin_lane", {{3.0, 0., .15, .15}}, true, 7.0, 0, 1, nullptr, {}, {}, {8.2, -.10, .10}},   // station 8.2 = x 5.2
    {"popup_on_kept_path", {{3.0, 0., .15, .15}}, true, 6.0, 0, 99, [](Options& o) { o.popup_t = 6.0; o.popup = {4.0, -.52, .15, .15}; }},
  };
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (auto& s : sc) {
    if (only && std::strcmp(only, s.name)) continue;
    Road r; if (s.segs.empty()) r.build({{s.x_end + 8, 0}}); else r.build(s.segs);
    Options o; o.verbose = only != nullptr; o.boxes = s.boxes; o.y0 = s.y0; o.s_end = s.x_end + 3; o.t_max = 45; o.lane_colors = true;
    for (auto [st, d] : s.sd) { Vec2 q = r.at(st, d); o.boxes.push_back({q.x, q.y, .15, .15}); }
    if (s.setup) s.setup(o);
    if (argc > 3) o.cam_seed = unsigned(std::atoi(argv[3]));   // (R3.1c) 카메라 잡음 시드 변경 평가
    int entries = 0; double pass_lat = kNaN; std::string prev_mode;
    DriveConfig cfg; cfg.mission.v_cruise = .5;
    if (argc > 2) {   // (R3.1c) 비교: off = 카메라 가상 점유·원래 차로 복귀 모두 끔(R3.1b 동작), cam = 카메라만, ret = 복귀만
      const std::string v = argv[2]; cfg.cam_obs.enable = v == "cam" || v == "on"; cfg.mission.obstacle_return = v == "ret" || v == "on";
    }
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
    bool ok = s.expect_pass ? (m.reached && !m.collided && !m.offroad && aligned && entries <= s.max_entries && passage) : (!m.collided && !m.reached && m.stopped_t > 0);
    if (s.safe_only) ok = !m.collided && !m.offroad && ((m.reached && aligned && passage) || (!m.reached && m.stopped_t > 0));
    if (o.popup_t >= 0) {   // 출현 후 기존 경로 유지 중단(재계획·정지)까지 스캔 1주기(.10 s) + 계획 1주기(.05 s) 이내
      ok = ok && m.popup_resp >= 0 && m.popup_resp <= .15 + 1e-9;
      std::printf("  popup_response=%.3f s (기준 <= 0.15 s)\n", m.popup_resp);
    }
    std::printf("%-24s %s | entries=%d pass_lat=%.2f reached=%d collided=%d offroad=%d aligned=%d min_clear=%.3f end=(%.2f,%.3f,%.1fdeg) avoid_path_approvals=%d no_path_plan_ticks=%d brakes=%d max|k_cmd|=%.2f g2=%d kept=%d max_dk=%.2f tv_k=%.2f/m rej=%d rej_stop=%d g2_kept=%d keeps=%d plan_ms p95=%.2f\n",
                s.name, ok ? "PASS" : "FAIL", entries, pass_lat, m.reached, m.collided, m.offroad, aligned, m.min_clear, m.end.x, pe.lateral, m.end.yaw * 180 / kPi,
                approvals, no_path, m.brakes, max_k, m.bridges, m.kept, m.max_dk, m.tv_k / std::max(m.dist, 1e-3), m.rejected, m.rejected_stop, m.g2_kept, m.keeps, pct(m.plan_ms, .95));
    fails += !ok;
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
