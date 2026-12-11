// 코너 안쪽선 우선 추종 (Run78A corner_track.py CornerTracker + local58.inner_reference 이식, 단순화).
// - 실제 관측된 안쪽선 굽힘(bend69)만 코너 방향을 확정. 바깥선으로 전환하지 않음.
// - 안쪽선을 90° 원호 모델로 맞춤(r61_fit_inner) -> 2프레임 일치 시 world 좌표로 고정.
// - 안쪽선이 안 보이면 고정 원호를 관측 예산(남은 원호 + 0.22 m) 안에서만 유지(blind hold).
// - 두 경계선이 정렬된 직선 차로로 2프레임 관측되면 종료(복귀).
#pragma once
#include <optional>
#include <string>
#include "tt02_core/lane.hpp"
#include "tt02_core/tracking.hpp"

namespace tt02 {
struct ArcFit { ArcModel inner; bool ok = false; };
ArcFit fit_inner_arc(const Polyline& points, int d);                          // r61_fit_inner
bool plan_corner_arc(const ArcModel& inner, double width, double offset, ArcModel& out, double& used_offset);
Polyline smooth58(const Polyline& path);                                        // local58.smooth
Polyline inner_reference(const Polyline& inner, int d, double offset = .25);    // 안쪽선 -> 차로 안쪽 offset
Polyline pair_center(const Polyline& left, const Polyline& right, double width = .52);
bool path_is_straight(const Polyline& p, double max_deg);
// 정렬된 두 경계선(폭 width±.17, 중심 방향 35도 이내) + path 가 그 중앙(.13 m 이내)이면 중앙 증거선, 아니면 빈 선 (코너 출구 판정. R3.1e 갈림길 종료에도 사용)
//   near(기본, 코너 출구): 공통 관측 구간 시작 x <= .85 m + 중앙선 직선 외삽의 차량 위치(x=0) 횡편차 <= .23 m (차량 근처 차선쌍 + 차량이 그 차로 안)
//   (R3.1f) near=false (갈림길 종료 전용): BEV 전체 범위의 전방 차선쌍. 차량 위치 조건은 쓰지 않음 (먼 차선쌍의 외삽은 도로 형상이지 차량 위치가 아님:
//   합류 후 차로가 옆으로 이동하는 구간, 실차 run80_20261212_035611). 차량 -> 그 중앙선 정합은 호출 측 hermite 연결·충돌 검사가 담당
Polyline exit_pair_evidence(const Polyline* L, const Polyline* R, const Polyline& path, double width, bool near = true);
// 원호(+접선 연장) 투영: station, signed lateral(+좌), distance
void arc_project(const ArcModel& a, Vec2 p, double& s, double& e, double& dist);

struct CornerOutput {
  int direction = 0;            // 0 직선
  bool use_arc = false;         // 원호 기준 사용
  ArcModel arc_world;           // world 좌표 원호 (use_arc)
  Polyline reference;           // 관측 기준 경로 (vehicle 좌표, 안쪽선 offset 또는 차로 중앙)
  bool reference_valid = false;
  bool blind = false;
  std::string status = "idle", reason;
};

class CornerTracker {
 public:
  double width = .52, offset = .25;
  // left/right: 노란(또는 미확인) 경계선 (촬영 시점 차량좌표). center: 추출기 중앙 경로.
  // left_inner_ok/right_inner_ok: 안쪽선 후보 자격 (흰 점선 확정이면 false). 출구 판정은 모든 경계선 사용.
  CornerOutput update(const Polyline* left, const Polyline* right, const Polyline& center, const Pose2& frame_pose,
                      double odo, double t, bool left_inner_ok = true, bool right_inner_ok = true);
  // 현재 자세에서 원호 유지 가능 여부 (blind 예산)
  bool arc_allowed(const Pose2& pose, double odo, double t) const;
  void reset();
  int locked_direction() const { return locked_; }
  const std::optional<ArcModel>& arc() const { return arc_world_; }
  const std::optional<ArcModel>& inner() const { return inner_world_; }
 private:
  void observe(const Polyline& pts, int d, const Pose2& fp, double odo, double t);
  bool exit_pair(const Polyline* left, const Polyline* right, const Polyline& path, const Pose2& fp, double t);
  int locked_ = 0;
  TurnEvidence evidence_;
  std::optional<ArcModel> arc_world_, inner_world_, pending_arc_, pending_inner_;
  double pending_t_ = -kInf; int good_n_ = 0;
  double last_seen_ = -kInf, last_odo_ = 0, last_frame_ = -kInf; double last_s_ = 0;
  std::string status_ = "idle";
  int exit_n_ = 0, pair_n_ = 0; double pair_t_ = -kInf; Polyline pair_ref_; Pose2 pair_pose_;
  int refit_n_ = 0; double refit_t_ = -kInf; std::optional<ArcModel> refit_inner_;
};
}  // namespace tt02
