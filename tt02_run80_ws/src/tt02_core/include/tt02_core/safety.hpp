// 독립 실시간 안전 검사기 (Run80 핵심 변경).
// 매 제어 주기마다: 최신 LiDAR 스캔(유효시간 기준 변경 없음 0.30 s) + 최신 자세 + 현재 추종 경로(world)
// -> 실제 제어 법칙 rollout 으로 차량 예상 궤적 생성 -> 점유 검사 -> 정지거리 기반 허용 속도.
// 계획기 계산 지연과 무관하게 동작. 계획 시점 스캔 나이를 쓰지 않음.
#pragma once
#include <string>
#include "tt02_core/scan.hpp"
#include "tt02_core/tracking.hpp"

namespace tt02 {
struct SafetyConfig {
  double max_scan_age = .30;    // [s] Run78A 와 동일 (완화 금지)
  double max_pose_age = .15;    // [s] motion71 50Hz
  double margin = .03;          // 점유 여유 [m] (obstacle_gap margin)
  double decel = .60;           // 안전 감속 가정 [m/s^2] (path_decel)
  double latency = .15;         // 명령->구동 지연 가정 [s] (실측 필요)
  double buffer = .03;          // 정지거리 추가 여유 [m]
  double horizon = 1.4;         // rollout 최대 거리 [m]
  double min_path_ahead = .12;  // 경로 끝까지 최소 잔여 [m]
  double planner_timeout = .50; // 계획기 heartbeat 소실 시 정지 [s]
  int min_beams = 360;          // 스캔 1회 최소 광선 수. 미만이면 센서 이상 (근거: Run78A 기록 2930 샘플 최소 720 의 1/2)
  int min_valid = 100;          // 반사 있는 광선 최소 수. 미만이면 무반사(차폐·모터 정지 등) -> 정상 빈 공간(ROI 점 0)과 구분
                                // (근거: Run78A 기록 최소 554. 다른 주행장 환경은 미확인)
};

struct SafetyInput {
  double now = 0;
  Pose2 pose; double pose_stamp = kNaN; bool pose_ok = false; double k = 0, speed = 0;
  const ScanFrame* scan = nullptr;
  bool lattice = false;
  const Polyline* path_world = nullptr;     // 현재 추종 경로 (확정)
  const ArcModel* arc_world = nullptr;      // 코너 원호 유지 모드
  double planner_stamp = kNaN;              // 마지막 계획 갱신 시각
  double v_request = 0;                     // 계획 속도 (음수 = 후진, 개루프 주차 단계만)
  int open_loop_steer_us = 0;               // 주차 개루프 단계: 고정 조향으로 진행 방향(전/후진) rollout 검사
};

struct SafetyResult {
  bool sensors_ok = false, path_ok = false;
  double v_allow = 0;          // 허용 속도 상한
  bool brake = false;          // 즉시 제동 필요 (충돌 envelope 위반 / 센서 소실 주행 중)
  double s_free = 0, clear = kInf, scan_age = kNaN, pose_age = kNaN;
  int n_points = 0, n_poses = 0;
  std::string reason;
};

class SafetySupervisor {
 public:
  SafetyConfig cfg; Footprint fp; SteerModel sm;
  SafetyResult check(const SafetyInput& in) const;
  // 스캔 유효성 (광선 수·반사 수). 정상 빈 공간(ROI 점 0, 먼 반사 다수)은 유효
  bool scan_valid(const ScanFrame& s) const { return s.n_beams >= cfg.min_beams && s.n_valid >= cfg.min_valid; }
  // 단일 rollout 궤적 vs 점군: 최초 침범 거리.
  //  - 시작 자세에서 차체 내부 점이 있으면 0 (즉시 정지)
  //  - 시작 시 여유(margin) 안쪽 점은 지금보다 가까워지는 순간 침범 (멀어지거나 유지만 허용)
  static double free_distance(const std::vector<Pose2>& poses, const Polyline& pts, const Footprint& f, double margin,
                              double* min_clear);
};
}  // namespace tt02
