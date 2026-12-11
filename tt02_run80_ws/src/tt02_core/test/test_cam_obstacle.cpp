// (R3.1c) CamObstacleTracker 단위 시험: 카메라 연속 검출 확정, LiDAR 실측 갱신·중복 방지, 옆 물체 오연결 방지, 만료·통과 삭제, 도로 밖 제외,
// 막힘 판정(위치오차 전체)과 회피 계획(위치오차 일부) 점유 크기. 합성 입력 (실차 아님)
#include <cstdio>
#include <string>
#include "tt02_core/cam_obstacle.hpp"
using namespace tt02;

static int fails = 0;
static void check(const char* name, bool ok, const std::string& info = "") {
  std::printf("%-34s %s %s\n", name, ok ? "PASS" : "FAIL", info.c_str()); fails += !ok;
}
static std::vector<Detection> det(double x, double y, double conf = .8) { return {{"obstacle", conf, x, y, 0}}; }
static Polyline face(double x, double y0, double y1) { Polyline p; for (double y = y0; y <= y1 + 1e-9; y += .02) p.push_back({x, y}); return p; }   // 스캔 순서 앞면 점
static double ext_y(const Polyline& p, bool mx) { double v = mx ? -1e9 : 1e9; for (auto& q : p) v = mx ? std::max(v, q.y) : std::min(v, q.y); return v; }

int main() {
  const Pose2 P0{0, 0, 0};
  {  // 1. 연속 검출 min_hits 전에는 가상 점유 없음, 이후 생성
    CamObstacleTracker t; int n2 = 0, n3 = 0; Polyline b, p;
    for (int i = 0; i < 3; ++i) { t.observe(det(2.0, 0), P0, i * .1); b.clear(); p.clear(); int n = t.update(P0, i * .1, {}, &b, &p); if (i == 1) n2 = n; if (i == 2) n3 = n; }
    check("confirm_after_min_hits", n2 == 0 && n3 == 1 && !b.empty() && !p.empty(), "n@2=" + std::to_string(n2) + " n@3=" + std::to_string(n3));
  }
  {  // 2. 검출 간격이 hit_gap_s 초과면 연속 수 초기화
    CamObstacleTracker t; Polyline b;
    t.observe(det(2.0, 0), P0, 0); t.observe(det(2.0, 0), P0, .1); t.observe(det(2.0, 0), P0, .8);   // .7 s 공백
    int n = t.update(P0, .8, {}, &b, nullptr);
    check("hit_gap_resets", n == 0 && t.tracks().size() == 1 && t.tracks()[0].hits == 1);
  }
  {  // 3. LiDAR 군집이 추정 영역 안: 실측 갱신 + 가상 점유 없음 (중복 방지)
    CamObstacleTracker t; Polyline b, p;
    for (int i = 0; i < 4; ++i) t.observe(det(1.5, .05), P0, i * .1);
    int n = t.update(P0, .3, face(1.62, -.12, .12), &b, &p);
    const auto& k = t.tracks()[0];
    check("lidar_dedupe_and_update", n == 0 && b.empty() && p.empty() && std::abs(k.w.x - 1.62) < .03 && k.err <= t.cfg.err0 + 1e-9,
          "n=" + std::to_string(n) + " w=(" + std::to_string(k.w.x) + "," + std::to_string(k.w.y) + ")");
    // LiDAR 가 이후 놓치면 lidar_hold_s 뒤 실측 위치에서 가상 점유 재개
    b.clear(); n = t.update(P0, .3 + t.cfg.lidar_hold_s + .05, {}, &b, nullptr);
    check("lidar_lost_resume_virtual", n == 1 && !b.empty() && ext_y(b, false) > -.25);
  }
  {  // 4. 옆 차로 다른 물체(LiDAR, 자기 카메라 추적 있음)를 이 장애물로 연결하지 않음 (실차 223520·시뮬 오연결 사례)
    CamObstacleTracker t; Polyline b;
    for (int i = 0; i < 4; ++i) { std::vector<Detection> d = {{"obstacle", .8, 2.0, .0, 0}, {"obstacle", .8, 1.95, .52, 0}}; t.observe(d, P0, i * .1); }
    int n = t.update(P0, .3, face(1.95, .30, .74), &b, nullptr);   // 옆 물체 앞면 y .30~.74 (가장자리가 이 장애물 추정 영역 횡 여유 안)
    check("no_steal_adjacent_cluster", n == 1 && ext_y(b, true) < .45, "n=" + std::to_string(n));
  }
  {  // 5. 만료 (마지막 관측 후 mem_s) 와 통과 삭제 (후륜축 뒤 차체 끝)
    CamObstacleTracker t; Polyline b;
    for (int i = 0; i < 3; ++i) t.observe(det(2.0, 0), P0, i * .1);
    t.update(P0, .2 + t.cfg.mem_s + .05, {}, &b, nullptr);
    const bool expired = t.tracks().empty();
    for (int i = 0; i < 3; ++i) t.observe(det(2.0, 0), P0, 5 + i * .1);
    Pose2 past{2.0 + t.fp.rear + .05, 0, 0};   // 장애물을 지나 앞으로 이동
    t.update(past, 5.25, {}, &b, nullptr);
    check("expire_and_pass_remove", expired && t.tracks().empty());
  }
  {  // 6. 도로 밖(추정 중심이 주행 가능 경계 밖) 은 가상 점유 없음
    CamObstacleTracker t; Polyline b; RoadFrame rf; for (double x = -.5; x <= 3.0; x += .1) rf.center.push_back({x, 0}); rf.d_left = .26; rf.d_right = -.78;
    for (int i = 0; i < 3; ++i) { std::vector<Detection> d = {{"obstacle", .8, 2.0, .41, 0}, {"obstacle", .8, 2.0, -.50, 0}}; t.observe(d, P0, i * .1); }
    int n = t.update(P0, .2, {}, &b, nullptr, &rf);
    check("offroad_excluded", n == 1 && ext_y(b, true) < .0, "n=" + std::to_string(n));
  }
  {  // 7. 점유 크기: 막힘 판정 = 공칭 + 위치오차, 회피 계획 = 공칭 + plan_err_ratio*위치오차 (원거리일수록 큼)
    CamObstacleTracker t; Polyline b, p, b1;
    for (int i = 0; i < 3; ++i) t.observe(det(2.5, 0), P0, i * .1);
    t.update(P0, .2, {}, &b, &p);
    const double e = t.cfg.err0 + t.cfg.err_k * 2.5, wb = ext_y(b, true), wp = ext_y(p, true);
    CamObstacleTracker t1; for (int i = 0; i < 3; ++i) t1.observe(det(1.0, 0), P0, i * .1); t1.update(P0, .2, {}, &b1, nullptr);
    check("block_vs_plan_extent", std::abs(wb - (t.cfg.half_w + e)) < .01 && std::abs(wp - (t.cfg.half_w + t.cfg.plan_err_ratio * e)) < .01 && ext_y(b1, true) < wb,
          "block=" + std::to_string(wb) + " plan=" + std::to_string(wp) + " near=" + std::to_string(ext_y(b1, true)));
  }
  {  // 8. 신뢰도·범위 밖 검출 무시, 사용 안 함(enable=false) 이면 추적 없음
    CamObstacleTracker t; t.observe(det(2.0, 0, .3), P0, 0); t.observe(det(3.5, 0), P0, 0); t.observe({{"cone", .9, 1.0, 0, 0}}, P0, 0);
    CamObstacleTracker t2; t2.cfg.enable = false; for (int i = 0; i < 3; ++i) t2.observe(det(2.0, 0), P0, i * .1); Polyline b; int n = t2.update(P0, .2, {}, &b, nullptr);
    check("filters_and_disable", t.tracks().empty() && t2.tracks().empty() && n == 0 && b.empty());
  }
  std::printf("fails=%d\n", fails); return fails ? 1 : 0;
}
