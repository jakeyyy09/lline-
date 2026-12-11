// R2-A 안전 결함 회귀 시험 (수정 전 FAIL 재현 -> 수정 후 PASS). 합성 입력, 모터 미사용.
#include <cstdio>
#include <cstring>
#include <vector>
#include "tt02_core/drive_core.hpp"
#include "tt02_core/scan.hpp"
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const char* detail = "") { std::printf("%-44s %s %s\n", name, ok ? "PASS" : "FAIL", detail); fails += !ok; }

// 직선 경로 (world, 원점 출발 +x)
static Polyline straight(double x0 = -.5, double x1 = 3.0) { Polyline p; for (double x = x0; x <= x1; x += .05) p.push_back({x, 0}); return p; }
static std::vector<Pose2> roll_straight(double len, double y = 0, double dyaw = 0) {
  std::vector<Pose2> v; Pose2 p{0, y, 0}; for (double s = 0; s <= len; s += .02) { v.push_back(p); p.x += .02 * std::cos(p.yaw); p.y += .02 * std::sin(p.yaw); p.yaw += dyaw * .02; } return v; }

// 장면: t 시각 자세 원점, 스캔(먼 벽 360 광선 + 지정 점)
static ScanFrame scan_at(double t, const Polyline& pts, int n_valid_far = 300) {
  ScanFrame s; s.stamp = t; s.pose = {0, 0, 0}; s.pose_ok = true; s.pts = pts;
  s.n_raw = int(pts.size()); s.n_beams = 360; s.n_valid = int(pts.size()) + n_valid_far; return s;
}
static LaneFrame lane_at(double t, uint32_t seq) {
  LaneFrame f; f.stamp = t; f.seq = seq; f.pose = {0, 0, 0}; f.pose_ok = true;
  for (double x = .45; x <= 1.8; x += .02) { f.center.push_back({x, 0}); f.left.push_back({x, .26}); f.right.push_back({x, -.26}); }
  f.has_left = f.has_right = true; f.left_yellow = f.right_yellow = 0;
  f.observed = {{'D', f.left}, {'D', f.right}};
  return f;
}
static DriveConfig cfg() { DriveConfig c; c.mission.start_state = "WAIT_START"; c.mission.v_cruise = .5; return c; }

// 준비 완료 상태의 코어 (정지 차량, t=0~1 s 입력)
static void feed_ready(DriveCore& d, double t1, const Polyline& pts = {}) {
  for (double t = 0; t <= t1 + 1e-9; t += .02) d.on_motion({t, {0, 0, 0}, 0, 0, 0, true});
  d.on_scan(scan_at(t1, pts));
  d.on_lane(lane_at(t1, 1));
  SignFrame sf; sf.stamp = t1; sf.seq = 1; d.on_signs(sf);
}

int main() {
  Footprint fp; LidarConfig lc;
  // ---------------- free_distance ----------------
  {  // A2-1: 차체 내부 점 (스캔-현재 자세 사이 이동으로 내부로 들어온 점) -> 즉시 정지
    auto poses = roll_straight(1.0); double mc;
    double s = SafetySupervisor::free_distance(poses, {{.20, 0}}, fp, .05, &mc);
    char b[64]; std::snprintf(b, sizeof b, "s_free=%.3f (기준 0)", s); check("free_distance_point_inside_body", s <= 1e-9, b);
  }
  {  // A2-2: 여유 영역(측면 3 cm) 점에 2 mm 더 접근하는 궤적 -> 침범 (멀어지는 경우만 허용). 기존 규칙은 1 cm 접근까지 허용
    auto poses = roll_straight(.6, 0, .5);    // 좌회전 곡률 0.5 1/m -> 좌측 점과의 거리 0.030 -> 0.028 m
    Polyline pts{{.10, fp.half + .03}}; double mc;
    double s = SafetySupervisor::free_distance(poses, pts, fp, .05, &mc);
    char b[64]; std::snprintf(b, sizeof b, "s_free=%.3f min_clear=%.4f (기준: 유한)", s, mc); check("free_distance_margin_zone_approach", std::isfinite(s), b);
  }
  {  // A2-3: 여유 영역 점에서 멀어지는 궤적 -> 허용 (기존 동작 유지)
    auto poses = roll_straight(.6, 0, -.3); Polyline pts{{.10, fp.half + .03}}; double mc;
    double s = SafetySupervisor::free_distance(poses, pts, fp, .05, &mc);
    char b[64]; std::snprintf(b, sizeof b, "s_free=%.3f (기준 inf)", s); check("free_distance_margin_zone_retreat", !std::isfinite(s), b);
  }
  {  // A2-4: 앞범퍼 1 cm 앞 점은 자기차체 필터에서 제거하면 안 됨 (Run78A drop_self_points / run6 사례)
    check("self_filter_keeps_point_ahead_of_bumper", !in_self(lc, fp, {fp.front + .01, 0}));
    check("self_filter_drops_body_interior", in_self(lc, fp, {.10, 0}));
  }
  // ---------------- SafetySupervisor 센서 유효성 ----------------
  {  // A3-1: 광선 0개 (센서 이상) 스캔 -> 센서 무효
    SafetySupervisor sup; Polyline path = straight();
    ScanFrame s; s.stamp = 1.0; s.pose_ok = true; s.n_beams = 0; s.n_valid = 0;
    SafetyInput in; in.now = 1.02; in.pose_stamp = 1.01; in.pose_ok = true; in.scan = &s; in.path_world = &path; in.planner_stamp = 1.0; in.v_request = .5;
    SafetyResult r = sup.check(in);
    check("safety_rejects_scan_without_valid_rays", !r.sensors_ok && r.v_allow == 0, r.reason.c_str());
    ScanFrame e = scan_at(1.0, {});   // 정상 빈 공간 (먼 반사 다수, ROI 내 점 0)
    in.scan = &e; r = sup.check(in);
    check("safety_accepts_normal_empty_roi", r.sensors_ok && r.v_allow > .3, r.reason.c_str());
  }
  // ---------------- 입력 순서 / 스캔 자세 ----------------
  {  // A3-2: 늦게 도착한 오래된 스캔이 최신 스캔을 덮어쓰면 안 됨
    DriveCore d(cfg()); feed_ready(d, .98); d.start(.98);
    d.on_motion({1.0, {0, 0, 0}, 0, 0, 0, true}); d.on_scan(scan_at(1.0, {})); d.on_scan(scan_at(.85, {}));
    ControlTelemetry ct; d.control_tick(1.02, &ct);
    char b[64]; std::snprintf(b, sizeof b, "scan_age=%.3f (기준 0.02)", ct.scan_age); check("stale_scan_does_not_overwrite", std::abs(ct.scan_age - .02) < 1e-6, b);
  }
  {  // A3-3: 스캔 시각 자세 미도착 -> 직전 정상 스캔 유지, 자세 도착 후 반영 (외삽 없음)
    DriveCore d(cfg()); feed_ready(d, 1.0); d.start(1.0);
    ScanFrame s = scan_at(1.03, {}); s.pose_ok = false;   // 이 시각 자세 아직 없음 (최신 자세 1.00)
    d.on_scan(s);
    ControlTelemetry ct; d.control_tick(1.03, &ct);
    char b[96]; std::snprintf(b, sizeof b, "reason=%s scan_age=%.3f (기준: 직전 스캔(1.00) 유지 0.03)", ct.safety_reason.c_str(), ct.scan_age);
    check("scan_waiting_pose_keeps_previous", std::abs(ct.scan_age - .03) < 1e-6, b);
    d.on_motion({1.04, {0, 0, 0}, 0, 0, 0, true}); d.control_tick(1.045, &ct);
    std::snprintf(b, sizeof b, "scan_age=%.3f (기준 0.015: 자세 도착 후 반영)", ct.scan_age);
    check("scan_bound_after_pose_arrives", std::abs(ct.scan_age - .015) < 1e-6, b);
  }
  {  // A3-4: 오래된 차선 프레임이 최신 프레임을 덮어쓰면 안 됨
    DriveCore d(cfg()); feed_ready(d, 1.0);
    d.on_lane(lane_at(1.01, 2)); d.on_lane(lane_at(.9, 3));
    PlanTelemetry pt = d.plan_tick(1.02);
    char b[64]; std::snprintf(b, sizeof b, "lane_seq=%u (기준 2)", pt.lane_seq); check("stale_lane_does_not_overwrite", pt.lane_seq == 2, b);
  }
  // ---------------- 출발 / 정지 ----------------
  {  // A1-1: 센서 미준비 상태 start 거부
    DriveCore d(cfg()); StartResult r = d.start(1.0);
    check("start_refused_without_sensors", !r.ok, r.reason.c_str());
    DriveCore d2(cfg()); feed_ready(d2, 1.0); r = d2.start(1.5);   // 입력 0.5 s 정지 -> 거부
    check("start_refused_with_stale_sensors", !r.ok, r.reason.c_str());
    DriveCore d3(cfg()); feed_ready(d3, 1.0); d3.set_start_block("dry_run"); r = d3.start(1.0);
    check("start_refused_when_blocked(dry_run)", !r.ok && r.reason == "dry_run", r.reason.c_str());
    DriveCore d4(cfg()); feed_ready(d4, 1.0); r = d4.start(1.0);
    check("start_accepted_when_ready", r.ok, r.reason.c_str());
  }
  {  // A1-2: start_state 가 WAIT_START 가 아니어도 start 서비스 전에는 출발 금지
    DriveConfig c = cfg(); c.mission.start_state = "BRANCH"; DriveCore d(c); feed_ready(d, 1.0);
    d.plan_tick(1.0); ControlTelemetry ct; int us = d.control_tick(1.02, &ct);
    char b[64]; std::snprintf(b, sizeof b, "throttle=%d source=%s", us, ct.speed_source); check("no_motion_before_start_service", us <= 1500 && !d.started(), b);
  }
  {  // A1-3: stop 후 start 재출발 허용 + 새 세대 계획 전까지 중립
    DriveCore d(cfg()); feed_ready(d, 1.0);
    bool s1 = d.start(1.0).ok; d.plan_tick(1.0); d.stop("test"); bool s2 = d.start(1.0).ok;
    ControlTelemetry ct; int us = d.control_tick(1.01, &ct);
    char b[96]; std::snprintf(b, sizeof b, "start1=%d restart=%d throttle=%d (기준: 재출발 허용, 새 계획 전 중립)", s1, s2, us);
    check("restart_after_stop_waits_new_plan", s1 && s2 && us <= 1500, b);
  }
  {  // A1-4: stop 이후 이전 계획 결과가 다시 주행을 허가하면 안 됨 (plan 계산 중 stop)
    DriveCore d(cfg()); feed_ready(d, 1.0); d.start(1.0);
    for (int i = 0; i < 3; ++i) d.plan_tick(1.0 + .05 * i);
    d.stop("test");
    ControlTelemetry ct; int worst = 0;
    for (int i = 0; i < 20; ++i) {
      double t = 1.15 + .02 * i; d.on_motion({t, {0, 0, 0}, 0, 0, 0, true}); d.on_scan(scan_at(t, {}));
      if (i % 3 == 0) d.plan_tick(t);
      worst = std::max(worst, d.control_tick(t, &ct));
    }
    char b[64]; std::snprintf(b, sizeof b, "max throttle=%d", worst); check("stop_latch_holds", worst <= 1500, b);
  }
  // ---------------- 주차 후진 ----------------
  {  // A8-1: 후진 단계에서 차량 바로 뒤 장애물 -> 후진 명령 금지
    DriveConfig c = cfg(); c.mission.start_state = "PARKING"; c.mission.parking_steps = {{1730, -.20, .50}};
    DriveCore d(c); feed_ready(d, 1.0, {{-fp.rear - .04, 0}, {-fp.rear - .04, .03}, {-fp.rear - .04, -.03}});
    d.start(1.0); d.plan_tick(1.0); ControlTelemetry ct; int lo = 1500;
    for (int i = 0; i < 10; ++i) { double t = 1.0 + .02 * i; d.on_motion({t, {0, 0, 0}, 0, 0, 0, true}); lo = std::min(lo, d.control_tick(t, &ct)); }
    char b[96]; std::snprintf(b, sizeof b, "min throttle=%d (후진 %d) reason=%s", lo, SpeedPI{}.reverse_us, ct.safety_reason.c_str());
    check("parking_reverse_respects_rear_obstacle", lo >= 1500, b);
  }
  {  // A8-2: 후진 단계에서 스캔 만료 -> 후진 명령 금지
    DriveConfig c = cfg(); c.mission.start_state = "PARKING"; c.mission.parking_steps = {{1730, -.20, .50}};
    DriveCore d(c); feed_ready(d, 1.0); d.start(1.0); d.plan_tick(1.0);
    ControlTelemetry ct; int lo = 1500;
    for (int i = 0; i < 10; ++i) { double t = 1.5 + .02 * i; d.on_motion({t, {0, 0, 0}, 0, 0, 0, true}); d.plan_tick(t); lo = std::min(lo, d.control_tick(t, &ct)); }
    char b[96]; std::snprintf(b, sizeof b, "min throttle=%d reason=%s", lo, ct.safety_reason.c_str());
    check("parking_reverse_requires_fresh_scan", lo >= 1500, b);
  }
  // ================= R3 (독립 검토 결함) =================
  {  // R3-1: 앞범퍼 0.5 mm 앞 점, 2 cm 전진 -> 미래 자세에서 차체 침범 = 충돌 (여유 이탈과 구분)
    auto poses = roll_straight(.02); double mc = -1;
    double s = SafetySupervisor::free_distance(poses, {{fp.front + .0005, 0}}, fp, .05, &mc);
    char b[96]; std::snprintf(b, sizeof b, "s_free=%.4f clear=%.4f (기준 s_free<=0.0005)", s, mc); check("R3_free_distance_future_body_contact", s <= .0005 + 1e-9, b);
    auto side = roll_straight(.20, 0, -.5);   // 우회전 쪽으로 진행, 측면 0.5 mm 점
    s = SafetySupervisor::free_distance(side, {{.15, -fp.half - .0005}}, fp, .05, &mc);
    std::snprintf(b, sizeof b, "s_free=%.4f (기준 유한)", s); check("R3_free_distance_side_contact_turning", std::isfinite(s), b);
    s = SafetySupervisor::free_distance(roll_straight(.30), {{.15, -fp.half - .0005}}, fp, .05, &mc);
    std::snprintf(b, sizeof b, "s_free=%.4f (기준 inf: 평행 진행은 가까워지지 않음)", s); check("R3_free_distance_side_parallel_allowed", !std::isfinite(s), b);
  }
  {  // R3-2: 자기차체 필터는 실제 차체 내부만. 측면·후면 1 cm 외부 점은 장애물 후보로 유지
    check("R3_self_filter_keeps_side_1cm", !in_self(lc, fp, {.10, fp.half + .01}) && !in_self(lc, fp, {.10, -fp.half - .01}));
    check("R3_self_filter_keeps_rear_1cm", !in_self(lc, fp, {-fp.rear - .01, 0}));
    check("R3_self_filter_drops_interior", in_self(lc, fp, {.10, fp.half - .01}));
  }
  {  // R3-3: 비정상 거리값(1000 m) 720 광선 -> 유효 반사 0, 센서 무효
    std::vector<float> rg(720, 1000.f); ScanFrame f;
    convert_scan(lc, fp, rg.data(), 720, -kPi, 2 * kPi / 720, f);
    SafetySupervisor sup; char b[96]; std::snprintf(b, sizeof b, "n_valid=%d pts=%zu valid=%d (기준 n_valid 0, 무효)", f.n_valid, f.pts.size(), int(sup.scan_valid(f)));
    check("R3_scan_absurd_range_invalid", f.n_valid == 0 && !sup.scan_valid(f), b);
  }
  {  // R3-4: 10.00, 10.02 이후 오래된 8.00 자세(수신 시각은 현재 10.03) -> 늦게 도착한 메시지로 폐기, 이력 유지 (10.01 스캔 결합)
    DriveCore d(cfg());
    for (double t = 9.0; t <= 10.02 + 1e-9; t += .02) d.on_motion({t, {0, 0, 0}, 0, 0, 0, true, t});
    d.on_motion({8.0, {0, 0, 0}, 0, 0, 0, true, 10.03});
    d.on_scan(scan_at(10.01, {}));
    ControlTelemetry ct; d.control_tick(10.03, &ct);
    char b[96]; std::snprintf(b, sizeof b, "scan_age=%.3f reason=%s (기준 0.02)", ct.scan_age, ct.safety_reason.c_str());
    check("R3_old_motion_keeps_history", std::abs(ct.scan_age - .02) < 1e-6, b);
  }
  {  // R3-4: 실제 시계 초기화(연속된 새 시간축) -> 인정. 주행 허가 중이면 정지
    DriveCore d(cfg()); feed_ready(d, 1.0); d.start(1.0);
    for (double t = 1.02; t <= 10.0; t += .02) d.on_motion({t, {0, 0, 0}, 0, 0, 0, true, t});
    for (int i = 0; i < 10; ++i) d.on_motion({.02 * i, {0, 0, 0}, 0, 0, 0, true, .02 * i});   // 노드 시계도 0 부근으로 (시계 초기화)
    d.on_scan(scan_at(.17, {}));                       // 새 시간축 스캔도 수용되어야 함
    ControlTelemetry ct; d.control_tick(.19, &ct);
    char b[128]; std::snprintf(b, sizeof b, "pose_age=%.3f scan_age=%.3f started=%d resets=%lu (기준: 새 시간축 자세·스캔 사용, 허가 해제)",
                               ct.pose_age, ct.scan_age, int(d.started()), (unsigned long)d.input_stats().clock_reset);
    check("R3_clock_reset_accepted_and_stops", std::abs(ct.pose_age - .01) < 1e-6 && std::abs(ct.scan_age - .02) < 1e-6 && !d.started() &&
                                               d.input_stats().clock_reset == 1, b);
  }
  {  // R3-4: 수신 시각 없는 역행 자세는 시계 초기화로 보지 않음 (stamp 만으로는 구분 불가 -> 폐기)
    DriveCore d(cfg()); feed_ready(d, 1.0);
    d.on_motion({.5, {0, 0, 0}, 0, 0, 0, true});
    check("R3_backward_without_rx_dropped", d.input_stats().clock_reset == 0 && d.input_stats().motion_stale == 1);
  }
  {  // R3-4: 스캔 자세 대기 상한 (.10 s): 자세 공백 후 늦게 온 자세로 오래된 스캔을 결합하지 않음, 사유 기록
    DriveCore d(cfg()); feed_ready(d, 1.0);
    ScanFrame s = scan_at(1.05, {}); s.pose_ok = false; s.rx = 1.05; d.on_scan(s);   // 1.05 자세 미도착 -> 대기
    d.on_motion({1.06, {0, 0, 0}, 0, 0, 0, true, 1.30});                               // 수신은 .25 s 뒤 -> 대기 상한 초과
    ControlTelemetry ct; d.control_tick(1.07, &ct);
    char b[128]; std::snprintf(b, sizeof b, "timeout=%lu scan_age=%.3f (기준: 폐기 1, 직전 정상 스캔 1.00 유지 -> 0.07)", (unsigned long)d.input_stats().scan_wait_timeout, ct.scan_age);
    check("R3_scan_wait_timeout_dropped", d.input_stats().scan_wait_timeout == 1 && std::abs(ct.scan_age - .07) < 1e-6, b);
  }
  {  // R3-5: 제어 계산 후·게시 전 stop -> 게시는 중립, stop 이후 마지막 게시 명령은 정지 측
    DriveCore d(cfg()); feed_ready(d, 1.0); d.start(1.0);
    std::vector<int> thr, steer; bool after_stop = false; int bad = 0;
    d.set_command_sinks([&](int us) { steer.push_back(us); if (after_stop && us != cfg().steer_center_us) ++bad; },
                        [&](int us) { thr.push_back(us); if (after_stop && us > 1500) ++bad; });
    int drive_us = 0;
    for (int i = 0; i < 10; ++i) { double t = 1.0 + .02 * i; d.on_motion({t, {0, 0, 0}, 0, 0, 0, true, t}); d.on_scan(scan_at(t, {})); d.on_lane(lane_at(t, 10 + i));
                                   if (i % 2 == 0) d.plan_tick(t); drive_us = std::max(drive_us, d.control_tick(t)); d.steer_tick(t); }
    bool fired = false;
    d.set_pre_publish_hook([&] { if (!fired) { fired = true; d.stop("overlap"); after_stop = true; } });
    int us = d.control_tick(1.20);
    d.set_pre_publish_hook(nullptr);
    int us_s = d.steer_tick(1.21); for (int i = 0; i < 5; ++i) d.control_tick(1.22 + .02 * i);
    char b[128]; std::snprintf(b, sizeof b, "drive_before=%d overlapped_pub=%d steer_after=%d bad=%d (기준: 계산 중 stop -> 1500, 이후 위반 0)", drive_us, us, us_s, bad);
    check("R3_stop_during_control_compute_publishes_neutral", drive_us > 1500 && us == 1500 && bad == 0 && !thr.empty() && thr.back() <= 1500, b);
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
