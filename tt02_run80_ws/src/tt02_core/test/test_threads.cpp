// R2-A 스레드 스트레스 시험: 노드와 같은 4개 주기(입력/계획 20 Hz/조향 30 Hz/제어 50 Hz) + start/stop 반복을 실제 스레드로 동시 실행.
// 불변조건: stop() 반환 이후 다음 start() 전까지 스로틀 > 1500 명령 없음. ThreadSanitizer 빌드(-fsanitize=thread)로 데이터 레이스 검사.
// 시간 배율 가속(실시간 아님). 합성 입력이며 ROS 실행기·Jetson 스케줄링은 검증하지 않음.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <thread>
#include "tt02_core/drive_core.hpp"
using namespace tt02;

int main(int argc, char** argv) {
  const double dur = argc > 1 ? std::atof(argv[1]) : 3.0;   // 실행 시간 [s] (벽시계)
  DriveConfig c; c.mission.start_state = "WAIT_START"; c.mission.v_cruise = .5;
  DriveCore d(c);
  std::atomic<bool> run{true};
  std::atomic<int> stop_epoch{0};      // 짝수: 정지 구간 시작 표시
  std::atomic<bool> stopped{true};
  std::atomic<long> drive_n{0}, violations{0}, ctrl_n{0}, plan_n{0}, steer_n{0}, starts_ok{0}, stops{0};
  auto t0 = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
  // 입력: 정지 차량, 전방 빈 공간, 정상 차선
  std::thread th_in([&] {
    uint32_t seq = 0;
    while (run) {
      double t = now();
      d.on_motion({t, {0, 0, 0}, 0, 0, 0, true});
      if (seq % 5 == 0) {
        ScanFrame s; s.stamp = t; s.pose_ok = true; s.n_beams = 360; s.n_valid = 300; d.on_scan(s);
        LaneFrame f; f.stamp = t; f.seq = seq + 1; f.pose_ok = true;
        for (double x = .45; x <= 1.8; x += .02) { f.center.push_back({x, 0}); f.left.push_back({x, .26}); f.right.push_back({x, -.26}); }
        f.has_left = f.has_right = true; f.left_yellow = f.right_yellow = 0; d.on_lane(f);
        SignFrame sf; sf.stamp = t; sf.seq = seq + 1; d.on_signs(sf);
      }
      ++seq; std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
  std::thread th_plan([&] { while (run) { d.plan_tick(now()); ++plan_n; std::this_thread::sleep_for(std::chrono::milliseconds(5)); } });
  std::thread th_steer([&] { while (run) { d.steer_tick(now()); ++steer_n; std::this_thread::sleep_for(std::chrono::milliseconds(3)); } });
  std::thread th_ctrl([&] {
    while (run) {
      bool was_stopped = stopped.load(std::memory_order_acquire); int e0 = stop_epoch.load();
      ControlTelemetry ct; int us = d.control_tick(now(), &ct); ++ctrl_n; if (us > 1500) ++drive_n;
      // stop() 완료 후 시작된 제어 주기에서 전진 명령이 나오면 위반 (start 와 겹친 주기는 제외)
      if (was_stopped && stopped.load() && e0 == stop_epoch.load() && us > 1500) ++violations;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  });
  std::thread th_svc([&] {   // 운용자: start/stop 반복
    int i = 0;
    while (run) {
      std::this_thread::sleep_for(std::chrono::milliseconds(40 + 7 * (i % 5)));
      if (i % 2 == 0) { stopped = false; ++stop_epoch; if (d.start(now()).ok) ++starts_ok; }
      else { d.stop("stress"); ++stops; stop_epoch += 2; stopped.store(true, std::memory_order_release); }
      ++i;
    }
  });
  std::this_thread::sleep_for(std::chrono::duration<double>(dur));
  run = false;
  for (auto* t : {&th_in, &th_plan, &th_steer, &th_ctrl, &th_svc}) t->join();
  bool ok = violations == 0 && starts_ok > 1 && drive_n > 0;   // drive_n: 허가 구간에 실제 전진 명령이 나왔는지 (불변조건 검사가 공허하지 않음)
  std::printf("threads_stress dur=%.1fs plan=%ld steer=%ld ctrl=%ld starts_ok=%ld stops=%ld drive_ticks=%ld violations=%ld -> %s\n",
              dur, plan_n.load(), steer_n.load(), ctrl_n.load(), starts_ok.load(), stops.load(), drive_n.load(), violations.load(), ok ? "PASS" : "FAIL");
  return ok ? 0 : 1;
}
