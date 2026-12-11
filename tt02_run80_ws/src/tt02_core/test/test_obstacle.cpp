// 장애물 회피 폐루프 (DriveCore 전체 경유, 합성 시뮬레이션, 실차 아님).
// R2-B: 기존 test_avoid.cpp(미션·계획기를 시험 안에서 따로 조립한 중복 실행 경로)를 실주행 코드(DriveCore)로 대체.
// 직선 3차로(폭 0.52 m, 경계 ±0.78 m) + 사각 장애물. 인식 모사·지연은 sim_world.hpp.
#include <cstring>
#include "sim_world.hpp"
using namespace sim;

struct Scenario { const char* name; std::vector<Box> boxes; bool expect_pass; double x_end; double y0 = 0; };
static int fails = 0;

int main(int argc, char** argv) {
  std::vector<Scenario> sc = {
    {"single_center", {{3.0, 0., .15, .15}}, true, 6.0},
    {"single_offset_right", {{3.0, -.15, .15, .2}}, true, 6.0},
    // Run78A 기록 근사 배치 [추정값, docs/ANALYSIS_Run78A.md §6]: O1 (1.19,-0.21) 진입 시, 이후 전방좌 O2 (d≈0, 폭 0.33), 전방우 O3 (d≈-0.85, 폭 0.27)
    {"run78a_like", {{3.19, -.21, .15, .15}, {4.4, 0., .15, .33}, {4.1, -.85, .15, .27}}, true, 7.0},
    // Run78A 실패 시점(65 s) 상태 근사 [추정값]: 자차 우측 이동 후 정지(d=-0.40), 좌근접 O1, 전방좌 O2 (폭0.33), 전방우 O3 (폭0.27)
    {"run78a_fail_state", {{.2 + .075, -.22 + .075, .15, .15}, {1.4 + .075, .0, .15, .33}, {1.1 + .075, -.85, .15, .27}}, true, 4.0, -.40},
    {"staggered_3", {{3.0, 0., .15, .2}, {4.8, -.52, .15, .2}, {6.6, .52, .15, .2}}, true, 9.0},
    {"all_lanes_blocked", {{3.0, .52, .15, .45}, {3.0, 0., .15, .45}, {3.0, -.52, .15, .45}}, false, 6.0},
    {"narrow_gaps_only", {{3.0, .45, .15, .5}, {3.0, -.10, .15, .42}, {3.0, -.62, .15, .32}}, false, 6.0},
  };
  const char* only = argc > 1 ? argv[1] : nullptr;
  for (auto& s : sc) {
    if (only && std::strcmp(only, s.name)) continue;
    Road r; r.build({{s.x_end + 8, 0}});
    Options o; o.verbose = only != nullptr; o.boxes = s.boxes; o.y0 = s.y0; o.s_end = s.x_end + 3; o.t_max = 45;
    DriveConfig cfg; cfg.mission.v_cruise = .5;
    int approvals = 0, no_path = 0; uint32_t last_seq = 0; double max_k = 0, last_t = -1;
    auto m = run(r, cfg, o, [&](double, const PlanTelemetry& p, const ControlTelemetry& c, const Pose2&) {
      max_k = std::max(max_k, std::abs(c.k_cmd));
      if (p.path_mode != "OBSTACLE" || p.t == last_t) return;   // 계획 주기(20 Hz)당 1회 집계
      last_t = p.t;
      if (!p.path_ok || p.cap_source == "avoid_no_path") ++no_path;
      if (p.path_seq != last_seq && std::strcmp(p.source, "avoid") == 0) { ++approvals; last_seq = p.path_seq; }
    });
    Projection pe = r.proj({m.end.x, m.end.y}); double bd = kInf; for (double l : r.lanes) bd = std::min(bd, std::abs(pe.lateral - l));
    bool aligned = m.reached && bd < .05 && std::abs(wrap(m.end.yaw)) < .06;
    bool ok = s.expect_pass ? (m.reached && !m.collided && !m.offroad && aligned) : (!m.collided && !m.reached && m.stopped_t > 0);
    std::printf("%-20s %s | reached=%d collided=%d offroad=%d aligned=%d min_clear=%.3f end=(%.2f,%.3f,%.1fdeg) avoid_path_approvals=%d no_path_plan_ticks=%d brakes=%d max|k_cmd|=%.2f g2=%d kept=%d max_dk=%.2f tv_k=%.2f/m plan_ms p95=%.2f\n",
                s.name, ok ? "PASS" : "FAIL", m.reached, m.collided, m.offroad, aligned, m.min_clear, m.end.x, pe.lateral, m.end.yaw * 180 / kPi,
                approvals, no_path, m.brakes, max_k, m.bridges, m.kept, m.max_dk, m.tv_k / std::max(m.dist, 1e-3), pct(m.plan_ms, .95));
    fails += !ok;
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
