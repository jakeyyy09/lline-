// 경로 미션: LaneFollow / Obstacle / Cones / Branch / Parking. (R2-A 동작 그대로 이관)
#include <cstdio>
#include <cstring>
#include "tt02_core/fork.hpp"
#include "tt02_core/g2_join.hpp"
#include "tt02_core/missions.hpp"
#include "tt02_core/corner.hpp"
#include "tt02_core/numeric.hpp"

namespace tt02 {
namespace {
bool is_active(const MissionBoard& b, const char* n) { return !std::strcmp(b.active, n); }
}  // namespace

// ================= LaneFollow =================
LaneFollowMission::LaneFollowMission(const DriveConfig& c) : c_(c) { corner_.width = c.lane_width; }
void LaneFollowMission::reset() { good_t_ = -1e18; good_odo_ = 0; }   // 코너 추적기(인식)는 유지
void LaneFollowMission::perceive(const PlanContext& c, MissionBoard& b) {
  cand_.reset(); arc_cand_.reset(); b.lane_cand.reset();
  if (!c.new_lane) return;
  // (R3.1d) 갈림길 경로(BRANCH) 추종 중에는 코너 추적 누적 안 함 (섬 경계선 꺾임을 코너 안쪽선으로 고정하지 않도록). 그 밖의 코너 동작은 그대로
  // (R3.1i) 합류 단계(역 V 통과 후)는 예외: 인계 후 추종할 차선 후보를 만들고 코너 추적을 미리 시작 (합류 직후 코너)
  if (c.last_path == PathRequest::Branch && !b.branch_merge) { corner_.reset(); corner_dir_ = 0; return; }
  const LaneFrame& f = *c.new_lane; const Pose2& P = c.pose;
  CornerOutput co = corner_.update(f.has_left ? &f.left : nullptr, f.has_right ? &f.right : nullptr, f.center, f.pose, f.odo, f.stamp,
                                   f.left_yellow != 0, f.right_yellow != 0);
  if (b.tel) { b.tel->corner_status = co.status; b.tel->corner_dir = co.direction; }
  corner_dir_ = co.direction;
  if (co.use_arc && corner_.arc_allowed(P, c.odo, c.t)) {
    arc_cand_ = co.arc_world;
    cand_ = to_world(P, co.arc_world.moved(P).sample(-.05, co.arc_world.radius * co.arc_world.angle + .6, .025));
  } else if (co.reference_valid) cand_ = to_world(f.pose, co.reference);
  b.lane_cand = cand_;   // (R3.1h) 공통 계획 모드의 복귀(인계) 후보
}
void LaneFollowMission::enter(const PlanContext& c, MissionBoard&) {
  // 인계 직후 새 차선 프레임이 없는 주기에도 인계 경로(차선 후보, 직전 주기 승인)를 기존 유지 조건(lane_hold_s/m)으로 유지 (경로 없음 정지 방지)
  if (c.active && c.active->source == PathSource::Lane && c.t - c.active->stamp <= c_.lane_hold_s) { good_t_ = c.active->stamp; good_odo_ = c.odo; }
}
MissionResult LaneFollowMission::update(const PlanContext&, MissionBoard&, MissionPlan& p) { p.path = PathRequest::Lane; return {}; }
std::optional<ActivePath> LaneFollowMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry&) {
  if (!cand_ || !usable_path(to_local(c.pose, *cand_), .50, 6)) return std::nullopt;
  good_t_ = c.t; good_odo_ = c.odo;
  return make_path(*cand_, arc_cand_ ? PathSource::Arc : PathSource::Lane, c, arc_cand_);
}
bool LaneFollowMission::keep(const PlanContext& c, const MissionPlan&, ActivePath& cur) const {
  if (cur.world.size() < 2 || !(cur.source == PathSource::Lane || cur.source == PathSource::Arc || cur.source == PathSource::Hold)) return false;
  bool arc_keep = cur.arc && corner_.arc_allowed(c.pose, c.odo, c.t);
  bool hold_ok = c.t - good_t_ <= c_.lane_hold_s && std::abs(c.odo - good_odo_) <= c_.lane_hold_m && path_ahead(cur, c.pose) >= .25;
  if (!arc_keep && !hold_ok) return false;
  // 새 프레임이 없을 때는 기존 승인 경로 그대로 (라벨 유지). 새 프레임이 거부된 경우만 Hold
  if (!arc_keep && (c.new_lane || cur.source == PathSource::Hold)) { cur.source = PathSource::Hold; cur.arc.reset(); }
  else if (!arc_keep) cur.arc.reset();
  return true;
}
bool LaneFollowMission::verify(const PlanContext& c, const MissionPlan&, const Polyline& local) const {
  if (!usable_path(local, .50, 6)) return false;
  if (!c.last_lane) return true;
  const LaneFrame& f = *c.last_lane;   // 관측 차로 경계(현재 차량좌표) 안쪽 .035 m
  Polyline l, r; if (f.has_left) l = to_local(c.pose, to_world(f.pose, f.left)); if (f.has_right) r = to_local(c.pose, to_world(f.pose, f.right));
  return inside_edges(local, f.has_left ? &l : nullptr, f.has_right ? &r : nullptr);
}
bool LaneFollowMission::blend_ok(const PlanContext&, const MissionPlan&, const ActivePath& cur) const {
  return cur.source == PathSource::Lane && corner_dir_ == 0;
}
void LaneFollowMission::finalize(const PlanContext& c, const ActivePath& next, MissionPlan& p) const {
  if (c.last_lane && c.t - c.last_lane->stamp > c_.lane_max_age && !(next.arc && corner_.arc_allowed(c.pose, c.odo, c.t))) {
    p.v_cap = std::min(p.v_cap, 0.); p.cap_source = "lane_stale";
  }
}

namespace {
// 노란 관측선 -> 다리: 최소 x 점이 선 내부이면 V 로 보고 그 점에서 두 다리로 분리 (각 다리 x 증가 순, 점 6개 이상)
std::vector<Polyline> yellow_legs(const LaneFrame& f) {
  std::vector<Polyline> out;
  for (auto& l : f.observed) {
    if (l.kind != 'Y') continue;
    Polyline p; for (auto& q : l.xy) if (std::isfinite(q.x) && std::isfinite(q.y)) p.push_back(q);
    if (p.size() < 6) continue;
    size_t k = 0; for (size_t i = 1; i < p.size(); ++i) if (p[i].x < p[k].x) k = i;
    for (Polyline g : {Polyline(p.begin(), p.begin() + k + 1), Polyline(p.begin() + k, p.end())}) {
      if (g.size() < 6) continue;
      if (g.front().x > g.back().x) std::reverse(g.begin(), g.end());
      out.push_back(std::move(g));
    }
  }
  return out;
}
std::vector<Polyline> legs_now(const LaneFrame& f, const Pose2& P) {   // 노란 다리 -> 현재 차량좌표
  std::vector<Polyline> legs = yellow_legs(f); for (auto& g : legs) g = to_local(P, to_world(f.pose, g)); return legs;
}
// (R3.1h) 분기 V 쌍: 두 노란 다리가 근거리 끝점(.08 m 이내)을 공유하고 그 앞 .40 m 에서 횡간격 .10 m 이상 (reverse_v 의 분기 V 판정과 같은 기준)
bool near_v_pair(const Polyline& a, const Polyline& b) {
  if (norm(a.front() - b.front()) > .08) return false;
  const double x = std::max(a.front().x, b.front().x) + .40;
  auto y_at = [&](const Polyline& g) { for (size_t i = 1; i < g.size(); ++i) if ((g[i - 1].x - x) * (g[i].x - x) <= 0 && g[i].x != g[i - 1].x) return g[i - 1].y + (g[i].y - g[i - 1].y) * (x - g[i - 1].x) / (g[i].x - g[i - 1].x); return kNaN; };
  const double dy = std::abs(y_at(a) - y_at(b));
  return std::isfinite(dy) && dy >= .10;
}
// (R3.1h) 경로 형상 자세(접선)로 차체 영역 점유 검사 (SafetySupervisor::free_distance, 여유 margin). 차량 위치부터 경로 위 dist 까지.
//   반환: 첫 침범 전 경로 거리 (막힘 없으면 kInf). 갈림길 연결 후보 선별용 (최종 승인은 rollout 검증)
double shape_block(const Polyline& p, const Polyline& pts, const Polyline* lines, const Footprint& fp, double margin, double line_in, double dist) {
  std::vector<Pose2> poses; const double s0 = project(p, {0, 0}).station; double s = 0, L = 0;
  for (size_t i = 1; i < p.size(); ++i) {
    s += norm(p[i] - p[i - 1]); if (s < s0) continue; if (s - s0 > dist) break;
    if (!poses.empty()) L += std::hypot(p[i].x - poses.back().x, p[i].y - poses.back().y);
    poses.push_back({p[i].x, p[i].y, std::atan2(p[i].y - p[i - 1].y, p[i].x - p[i - 1].x)});
  }
  if (poses.size() < 2 || (pts.empty() && (!lines || lines->empty()))) return kInf;
  const double f = CorridorPlanner::cons_free(poses, pts, lines, fp, margin, line_in);
  return f < L - 1e-6 ? f : kInf;
}
// 선 양 끝 접선 연장 (back: 시작점 뒤로, fwd: 끝점 앞으로, .05 m 간격)
Polyline extend_line(const Polyline& p, double back, double fwd) {
  if (p.size() < 4) return p;
  const size_t n = p.size(); Vec2 d0 = p[0] - p[3], d1 = p[n - 1] - p[n - 4]; const double l0 = norm(d0), l1 = norm(d1);
  Polyline o;
  if (l0 > 1e-3) for (double e = back; e > 1e-9; e -= .05) o.push_back(p[0] + d0 * (e / l0));
  o.insert(o.end(), p.begin(), p.end());
  if (l1 > 1e-3) for (double e = .05; e <= fwd + 1e-9; e += .05) o.push_back(p[n - 1] + d1 * (e / l1));
  return o;
}
// 처음 외곽선 (추적 이력 없음): 선택 방향(s) 노란 다리 중 근거리 끝점이 가장 바깥 (s*y >= .15, 길이 >= .25)
//   근거리 끝점 기준: 합류 깔때기처럼 외곽선이 안쪽으로 꺾여도 판정 유지 (R3.1d 중앙값 기준 실패, 실차 run80_20261212_023723)
const Polyline* fresh_outer(const std::vector<Polyline>& legs, int s) {
  const Polyline* o = nullptr;
  for (auto& g : legs) if (length(g) >= .25 && s * g.front().y >= .15 && (!o || s * g.front().y > s * o->front().y)) o = &g;
  return o;
}
// (R3.1f) 외곽선 추적: 직전까지 추적한 외곽선 전체 형상 prev(현재 차량좌표, .10 m 재표본, 뒤쪽 .3 m 접선 연장, 앞쪽 연장 없음)와
//   노란 다리의 겹침 구간에서 위치(법선 거리 중앙값 <= .10 m)·국부 방향(같은 지점 prev 접선과 방향차 중앙값 <= 20도)·겹침 길이(>= .20 m)를 비교.
//   연결성: 다리 점을 근거리부터 따라가며 prev 위에 투영되는 구간이 끊김 없이 이어지다가 prev 먼 끝에서만 벗어나야 하고(중간 이탈 = 다른 선),
//   벗어나는 지점이 prev 끝 위(.10 m 이내)여야 함. 벗어난 뒤(prev 앞, 새로 보이는 부분)는 형상 제한 없음 -> 급하게 꺾이는 외곽선도 같은 선으로 유지.
//   (R3.1e 직선 예측선 + 전체 방향차 판정은 꺾임 이후 부분까지 직선과 비교해 같은 선을 잃음, 실차 run80_20261212_035611 58.9 s)
const Polyline* track_outer(const std::vector<Polyline>& legs, const Polyline& prev) {
  const Polyline* best = nullptr; double bs = kInf; const double L = length(prev);
  if (prev.size() < 2) return nullptr;
  for (auto& g : legs) {
    Polyline r = resample(g, .10); std::vector<double> d, h; double s0 = kInf, s1 = -kInf; bool left = false, conn = true; size_t last = 0;
    for (size_t i = 0; i < r.size() && r.size() >= 2; ++i) {
      Projection pr = project(prev, r[i]);
      if (pr.station <= .01) { if (d.empty()) continue; conn = false; break; }   // 겹침 시작 후 뒤로 되돌아감
      if (pr.station >= L - .01) { left = true; if (!d.empty()) s1 = L; break; }  // prev 먼 끝 통과: 겹침은 prev 끝까지, 이후는 새로 보이는 부분
      Vec2 v = i + 1 < r.size() ? r[i + 1] - r[i] : r[i] - r[i - 1];
      d.push_back(pr.distance); h.push_back(std::abs(wrap(std::atan2(v.y, v.x) - pr.heading)));
      s0 = std::min(s0, pr.station); s1 = std::max(s1, pr.station); last = i;
    }
    if (!conn || d.size() < 3 || s1 - s0 < .20 - 1e-6) continue;
    if (left && norm(r[last] - prev.back()) > .10 + .10 + 1e-6 && d.back() > .10) continue;   // prev 끝을 벗어나는 지점이 prev 위가 아님
    const double md = np_median(d), mh = np_median(h);
    if (md > .10 || mh > 20 * kPi / 180) continue;
    if (md + .2 * mh < bs) { bs = md + .2 * mh; best = &g; }
  }
  return best;
}
// (R3.1f) 외곽선 형상 누적: g + (g 가 prev 위(.10 m 이내)에서 끝나면) prev 의 g 이후 부분 (현재 차량좌표).
//   새 검출이 먼 쪽에서 잘려도 이미 관측한 앞쪽 형상 유지 (실차 run80_20261212_035611 58.85 s: 외곽선 0.49~1.03 m 로 잘린 프레임).
//   g 시작 뒤쪽(차량 옆·뒤)은 누적하지 않음: 경로 평활 구간이 바뀌어 깔때기 추종이 늦어짐 (폐루프 fun_L .7 시험)
Polyline merge_outer(const Polyline& prev, const Polyline& g) {
  if (prev.size() < 2 || g.size() < 2) return g;
  Polyline out = g;
  Projection pe = project(prev, g.back());
  if (pe.distance <= .10 && pe.station < length(prev) - .05) {
    double s = 0; for (size_t i = 1; i < prev.size(); ++i) { s += norm(prev[i] - prev[i - 1]); if (s > pe.station + .05) out.push_back(prev[i]); }
  }
  return out;
}
// 역 V(섬 끝) 관측. 자차 차로 섬 경계선 g = 외곽선이 아닌 노란 다리(길이 >= .25 m, 외곽선 안쪽 간격 >= .15 m) 중 차량에 가장 가까이서 시작하는 다리
//   (근거리 끝점 x 최소(외곽선 포함, R3.1f) + .05 m 이내), 그중 간격이 가장 작은 다리. 깔때기에서 앞쪽에서 들어오는 반대편 외곽선 배제 (실차 run80_20261212_023723)
//   분기 V 쌍(근거리 끝점 .08 m 이내 공유 + 그 앞 .40 m 에서 횡간격 .10 m 이상 = 분기 꼭짓점)이 시야에 있으면 판단하지 않음(false).
//   (인식기가 같은 선을 잘린 사본과 함께 중복 출력하므로 끝점 거리가 아닌 같은 x 의 횡간격으로 판정, 실차 run80_20261212_023723)
//   g 의 간격이 1.25 차로폭 이하이고 다음 중 하나면 역 V(섬 끝이 시야 안):
//   (1) 다른 다리와 먼 끝점 공유(역 V 쌍, 분기 V 쌍과 대칭)  (2) g 가 섬 끝에서 되돌아 꺾임(최대 x 점이 선 내부, x .03 m 이상 복귀)
//   (3) g 가 외곽선 끝보다 .25 m 이상 앞에서 끝남  (4) 외곽선과의 간격이 먼 끝으로 갈수록 .10 m 이상 벌어짐
bool reverse_v(const std::vector<Polyline>& legs, const Polyline& outer, int s, double w) {
  const Polyline ext = extend_line(resample(outer, .10), .5, .8);
  auto y_at = [](const Polyline& g, double x) {   // x 를 처음 지나는 점의 y
    for (size_t i = 1; i < g.size(); ++i)
      if ((g[i - 1].x - x) * (g[i].x - x) <= 0 && g[i].x != g[i - 1].x) return g[i - 1].y + (g[i].y - g[i - 1].y) * (x - g[i - 1].x) / (g[i].x - g[i - 1].x);
    return kNaN;
  };
  auto far_pt = [](const Polyline& g) { size_t k = 0; for (size_t i = 1; i < g.size(); ++i) if (g[i].x > g[k].x) k = i; return k; };
  auto v_pair = [&](const Polyline& a, const Polyline& b, bool near) {   // near: 근거리 끝점 공유 후 앞으로 벌어짐 / far: 먼 끝점 공유, 뒤로 벌어짐
    const Vec2 pa = near ? a.front() : a[far_pt(a)], pb = near ? b.front() : b[far_pt(b)];
    if (norm(pa - pb) > .08) return false;
    const double x = near ? std::max(pa.x, pb.x) + .40 : std::min(pa.x, pb.x) - .40, dy = std::abs(y_at(a, x) - y_at(b, x));
    return std::isfinite(dy) && dy >= .10;
  };
  for (auto& a : legs) for (auto& b : legs) if (&a < &b && &a != &outer && &b != &outer && v_pair(a, b, true)) return false;
  auto gap = [&](const Polyline& l) { return -s * project(ext, l.front()).lateral; };   // 외곽선에서 안쪽(+) 간격
  auto cand = [&](const Polyline& l) { return &l != &outer && length(l) >= .25 && gap(l) >= .15; };
  // (R3.1f) 기준 x0 에 외곽선 근거리 끝점 포함: 자차 차로 섬 경계선은 외곽선과 같이 차량 옆(근거리)부터 관측됨.
  //   합류 후 앞쪽에서 시작하는 반대편 도로 경계선을 섬 경계선으로 오인하지 않음 (실차 run80_20261212_035611 58.0 s~: 시작 x 1.1 m)
  double x0 = outer.empty() ? kInf : outer.front().x; for (auto& l : legs) if (cand(l)) x0 = std::min(x0, l.front().x);
  const Polyline* g = nullptr; double gn = kInf;
  for (auto& l : legs) if (cand(l) && l.front().x <= x0 + .05 && gap(l) < gn) { gn = gap(l); g = &l; }
  if (!g || gn > 1.25 * w) return false;
  for (auto& b : legs) if (&b != g && &b != &outer && v_pair(*g, b, false)) return true;
  const size_t kf = far_pt(*g);
  double back = 0; for (size_t i = kf; i < g->size(); ++i) back = std::max(back, (*g)[kf].x - (*g)[i].x);
  if (back >= .03) return true;
  double ox = -kInf; for (auto& q : outer) ox = std::max(ox, q.x);
  const double gf = -s * project(ext, (*g)[kf]).lateral;
  return (*g)[kf].x < ox - .25 || gf - gn >= .10;
}
constexpr double kBranchExitHoldS = .5;   // [가정] 역 V 미관측 + 정상 차선쌍 + 연결 가능 동시 유지 시간
constexpr int kReverseVConfirm = 3;       // [가정] 역 V 관측 이력 확정 연속 프레임
}  // namespace

// ================= Obstacle (R3.1h 공통 계획 모드) =================
// 판단 (매 주기, 장애물·A/B·섬 동시): 기본 경로(현재 확정 경로) 가 공통 제약(LiDAR 전체 + 확인된 섬 경계 기억)에서 안전하고 목표에 적합하면 기본 주행,
//   아니면 공통 계획기(CorridorPath DP + 목표 영역). 진입 근거: (1) 기본 경로가 카메라 확인 대상(매칭 기억)과 충돌 (A안)
//   (2) A/B 목표 방향에 차로가 더 있다는 긍정 근거 (카메라 장애물 확인과 무관). 둘 다 진입 시점에 계획 가능해야 진입 (불가: 감속 + 기본 경로 유지, 근접 정지는 SafetySupervisor)
// 복귀: 차선 후보가 공통 검증 통과 + 차량 위치 횡오차 < corridor_tol + 목표 적합(미확정 / 목표 쪽 경계 노란선 관측, 섬 기억 없음) -> PathArbiter 가 실제 선택한 주기에만 전환.
//   대상 기억은 종료 조건이 아님 (복귀 경로를 최신 스캔으로 검증: 도로 모델 좌표 변동·카메라 시야 이탈과 무관)
namespace {
bool wrong_lane(const LocalRoad& r, int side) {   // 목표 방향에 관측 근거가 있는 차로가 더 있음 (차로는 관측선 범위 안에서만 생성)
  for (double l : r.frame.lanes) if (side * (l - r.lane_d) > r.frame.lane_width / 2) return true;
  return false;
}
}  // namespace
ObstacleMission::ObstacleMission(const DriveConfig& c) : c_(c) { gen_.planner.cfg = c.avoid; gen_.planner.fp = c.fp; }
void ObstacleMission::reset() { gen_.reset(); done_ = false; target_w_.clear(); obs_odo_ = kNaN; obs_t_ = -1e18; block_t_ = -1e18; side_ = 0; isl_.clear(); lane_cand_.reset(); goal_ = false; }
std::string ObstacleMission::mode() const { return goal_ ? "OBSTACLE:goal" : "OBSTACLE"; }
void ObstacleMission::observe(const PlanContext& c, MissionBoard& b) {
  if (b.obstacle_blocking && c.t >= block_t_) { obs_odo_ = c.odo; obs_t_ = c.t; }   // (R3.1d A안) 기본 경로를 막는 군집 자체의 카메라 매칭만 확인
  // (R3.1g) 카메라 확인 대상 기억(world): 진입 판단 전용. 미션 밖에서는 확인 기억(obstacle_mem_s/m) 만료 시 삭제
  const bool active = std::strcmp(b.active, name()) == 0;
  if (!active && !confirmed(c)) target_w_.clear();
  if (c.t >= block_t_) for (auto& q : b.obstacle_pts) {
    Vec2 w = c.pose.to_world(q); bool dup = false;
    for (auto& e : target_w_) if (std::abs(e.x - w.x) < .02 && std::abs(e.y - w.y) < .02) { dup = true; break; }
    if (!dup) target_w_.push_back(w);
  }
  target_w_.erase(std::remove_if(target_w_.begin(), target_w_.end(), [&](const Vec2& w) { return c.pose.to_local(w).x < -1.0; }), target_w_.end());
  side_ = b.target_side; isl_ = b.island_w; lane_cand_ = b.lane_cand;
  gen_.extra = to_local(c.pose, isl_);   // 이번 주기 공통 제약 (계획·유지·검증·인계 검증 동일)
}
Polyline ObstacleMission::cons(const PlanContext& c) const { Polyline p = *c.pts; p.insert(p.end(), gen_.extra.begin(), gen_.extra.end()); return p; }
RoadFrame ObstacleMission::goal_road(const PlanContext& c) const {
  RoadFrame rf = c.road->frame;
  if (side_ && !rf.lanes.empty()) {   // 목표 = 목표 방향 가장 바깥 관측 차로 (노란선 미관측이면 관측 범위까지만: 미관측 영역 진입 없음)
    rf.goal = side_ > 0 ? *std::max_element(rf.lanes.begin(), rf.lanes.end()) : *std::min_element(rf.lanes.begin(), rf.lanes.end());
    rf.goal_hard = !isl_.empty();   // 확인된 섬: 목표 쪽 통과 영역 종단 경로만 (도달 불가 = 경로 없음 -> 정지, 반대 방향 진입 금지)
  }
  return rf;
}
bool ObstacleMission::base_hit(const MissionBoard& b, const Polyline& pts, const Polyline* lines, double* free) const {
  if (b.base_poses.size() < 2 || (pts.empty() && (!lines || lines->empty()))) { if (free) *free = kNaN; return false; }
  const double f = CorridorPlanner::cons_free(b.base_poses, pts, lines, c_.fp, c_.avoid.margin, c_.avoid.edge_margin + .01);
  if (free) *free = f;
  return f < b.base_len - 1e-6;
}
bool ObstacleMission::confirmed(const PlanContext& c) const {
  const MissionConfig& m = c_.mission;
  return c.t >= block_t_ && std::isfinite(obs_odo_) && c.odo - obs_odo_ <= m.obstacle_mem_m && c.t - obs_t_ <= m.obstacle_mem_s;
}
bool ObstacleMission::trigger(const PlanContext& c, const MissionBoard& b) const {
  entry_ = 0; probe_t_ = kNaN; probe_obs_ = false;
  if (b.cone_corridor || c.t < block_t_ || !c.road || !c.road->ok || c.road->frame.center.size() < 2) return false;
  // A안: 카메라 확인 대상이 기본 경로 또는 (R3.1j) 자차 차로 통로를 막음 (같은 확인 대상 점만)
  const Polyline tgt = to_local(c.pose, target_w_);
  const bool obstacle = confirmed(c) && (base_hit(b, tgt) || lane_corridor_hit(c, tgt, c_));
  const bool goal = side_ != 0 && wrong_lane(*c.road, side_);                        // 목표 차로 변경: 카메라 무관
  if (!obstacle && !goal) return false;
  // 진입 = 지금 공통 계획기로 경로가 있을 때만 (코너 도중 도로 모델 불일치 등 계획 불가: 기본 경로 유지 + 감속, R3.1b 원호 규칙을 모든 경로로 일반화)
  AvoidPlan ap = gen_.planner.plan(goal_road(c), cons(c), c.k, std::max(c.speed, .2), {});
  probe_t_ = c.t; probe_reason_ = ap.reason; probe_obs_ = obstacle;
  if (!ap.ok) return false;
  entry_ = obstacle ? 1 : 2;
  return true;
}
void ObstacleMission::enter(const PlanContext&, MissionBoard&) { gen_.reset(); done_ = false; goal_ = entry_ == 2; hand_.clear(); }
MissionResult ObstacleMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Avoid; cap(p, m.v_obstacle, goal_ ? "lane_change" : "obstacle");
  if (!gen_.ok) { cap(p, 0, "avoid_no_path"); p.info = "no safe path: stop and replan"; }
  b.goal_state = gen_.goal_state;
  if (!hand_.empty()) p.info = hand_;
  bool done = done_; done_ = false;
  if (done) {   // 인계 경로(차선 후보)가 직전 주기에 실제 선택됨
    obs_odo_ = kNaN; obs_t_ = -1e18; target_w_.clear(); block_t_ = c.t + m.obstacle_retry_s; p.path = PathRequest::Lane;
    return {MissionNext::Lane, goal_ ? "lane_change_done" : "avoid_done"};
  }
  return {};
}
void ObstacleMission::advise_idle(const PlanContext& c, const MissionBoard& b, MissionPlan& p) const {
  // 기본 경로가 공통 제약(LiDAR 전체 + 섬)에 막힘: 진입하지 않은 경우 감속 (미확인 물체 / 계획 불가). 근접 정지는 SafetySupervisor
  double free = kNaN; const bool hit = base_hit(b, *c.pts, &gen_.extra, &free);
  if (b.tel) { b.tel->path_blocked = hit; b.tel->path_block_s = free; }
  if (!hit) return;
  const bool tried = probe_t_ == c.t;
  // (R3.1j) 확인 장애물 + 계획 불가: 자유거리 block_hold_m 이하에서 접근 중단 (정지 상태에서 매 주기 재계획). 계속 접근하면 회피 공간을 잃음
  if (tried && probe_obs_ && free <= c_.mission.block_hold_m) cap(p, 0, "blocked_no_plan_hold");
  else cap(p, c_.mission.v_block, tried ? "blocked_no_plan" : "lane_blocked_unconfirmed");
  if (tried && b.tel) b.tel->avoid_reason = "probe:" + probe_reason_;
}
std::optional<ActivePath> ObstacleMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry& tel) {
  const LocalRoad& road = *c.road;
  if (!road.ok) tel.avoid_reason = "road_stale";
  std::optional<ActivePath> cand;
  if (auto w = gen_.step(goal_road(c), c, PathSource::Avoid, &tel.avoid_reason)) cand = make_path(*w, PathSource::Avoid, c);
  tel.avoid_reason += std::string(" goal=") + std::to_string(side_) + ":" + std::to_string(gen_.goal_state);
  // 인계(복귀) 후보: 이번 차선 프레임 후보 + 새 스캔 + 차량 위치 횡오차 + 목표 적합. 공통 검증·추종 가능성은 PathArbiter (verify = 공통 검증)
  hand_.clear();
  if (cand || !lane_cand_ || !c.scan || !road.ok) return cand;   // 계획 경로 갱신 필요 주기에는 인계 보류
  const bool fit = side_ == 0 || (isl_.empty() && !wrong_lane(road, side_) && (side_ > 0 ? road.frame.edge_left : road.frame.edge_right) == 1);
  const double e = std::abs(project(to_local(c.pose, *lane_cand_), {0, 0}).lateral);
  char buf[96]; std::snprintf(buf, sizeof buf, "handover: fit=%d off=%.2f", fit, e); hand_ = buf;
  if (!fit || !(e < c_.arbiter.corridor_tol)) return cand;
  // 복귀 후보 = 복귀 후 기본 경로: 진입 판단과 같은 구간(blocked_ahead)·같은 제약(LiDAR 전체 + 섬)으로 차체 영역 검사 (복귀 직후 재진입 방지)
  std::vector<Pose2> ps; const Polyline ll = to_local(c.pose, *lane_cand_);
  const double len = path_poses(ll, c.k, c.speed, c_.blocked_ahead, ps);
  //   제약에 카메라 확인 대상 기억(world, 여러 스캔 합집합) 포함: 측면 사각지대·스캔별 가장자리 변동으로 대상 일부가 이번 스캔에 없어도 복귀 경로가 대상을 지나지 않음
  //   (기억은 종료 조건이 아니라 충돌 제약: 복귀 경로가 기억 점과 겹칠 때만 복귀 보류)
  Polyline hc = *c.pts; { Polyline tw = to_local(c.pose, target_w_); hc.insert(hc.end(), tw.begin(), tw.end()); }
  const double f = ps.size() > 1 ? CorridorPlanner::cons_free(ps, hc, &gen_.extra, c_.fp, c_.avoid.margin, c_.avoid.edge_margin + .01) : kNaN;
  //   검사 길이 하한 = 신규 경로 승인 rollout 거리(track_check_m): 가림·곡선 시야로 짧아진 후보는 장애물 앞에서 끝나 통과할 수 있으므로 인계 근거 아님
  //   + 후보 경로 자체(수렴 위치)의 기하 자세 차체 영역 검사: rollout 은 조향 지연으로 수렴 전에 대상 옆을 지나 통과할 수 있음 -> 차선 자체가 막힌 동안 복귀 보류
  //     (복귀 후 매 프레임 차선 경로는 차선 중심으로 수렴하므로, 같은 차선 경로가 대상과 겹치면 복귀 직후 다시 막힘)
  const double g = shape_block(ll, hc, &gen_.extra, c_.fp, c_.avoid.margin, c_.avoid.edge_margin + .01, c_.blocked_ahead);
  std::snprintf(buf, sizeof buf, "handover: fit=%d off=%.2f free=%.2f/%.2f shape=%.2f", fit, e, f, len, g); hand_ = buf;
  if (!(len >= c_.arbiter.track_check_m - 1e-6) || !(f >= len - 1e-6) || std::isfinite(g)) return cand;
  return make_path(*lane_cand_, PathSource::Lane, c);
}
void ObstacleMission::finalize(const PlanContext& c, const ActivePath& next, MissionPlan&) const {
  if (next.source == PathSource::Lane && next.stamp == c.t) done_ = true;   // 인계 후보가 이번 주기에 실제 승인된 경우만 전환
}

// ================= Cones =================
ConeMission::ConeMission(const DriveConfig& c) : c_(c) { gen_.planner.cfg = c.avoid; gen_.planner.fp = c.fp; cones_.cfg = c.cone; }
void ConeMission::reset() { gen_.reset(); prior_.reset(); corridor_ = exit_ = false; passed0_ = 0; clear_odo_ = kNaN; odo0_ = 0; block_ = -1e18; }   // 콘 추적기(인식)는 유지
void ConeMission::perceive(const PlanContext& c, MissionBoard& b) {
  // 카메라 cone 지면점(촬영 시각 자세로 world 고정) + 스캔 군집 추적 -> 통로 기하
  const ConeConfig& cc = c_.cone; const Pose2& P = c.pose;
  if (c.new_signs) for (auto& d : c.new_signs->dets) {
    PoseSample ps;
    if (d.cls == "cone" && d.conf >= cc.auth_conf && std::isfinite(d.x) && std::isfinite(d.y) && c.hist->at(c.new_signs->stamp, ps) && ps.valid)
      auth_.push_back({c.new_signs->stamp, ps.pose.to_world({d.x, d.y})});
  }
  auth_.erase(std::remove_if(auth_.begin(), auth_.end(), [&](auto& a) { return c.t - a.first > cc.auth_age; }), auth_.end());
  if (c.scan && c.scan->stamp != scan_stamp_) {
    scan_stamp_ = c.scan->stamp; std::vector<Vec2> aw; for (auto& a : auth_) aw.push_back(a.second);
    cones_.update(cluster_scan(c.scan->pts, cc.link, 1), c.scan->pose, aw, P, c_.mission.rear_x);
  }
  const bool in_cones = c.last_path == PathRequest::Cones;
  if (!in_cones) { prior_.reset(); exit_ = false; }
  std::optional<ConeGeometry> prior_l;
  if (prior_) { const Pose2& w = prior_->first; Vec2 q = P.to_local({w.x, w.y}); double h = wrap(w.yaw - P.yaw);
    prior_l = ConeGeometry{h, -q.x * std::sin(h) + q.y * std::cos(h), prior_->second, false}; }
  Polyline cones_l = cones_.confirmed_local(P);
  std::optional<ConeGeometry> geo = cone_geometry(cones_l, in_cones, prior_l ? &*prior_l : nullptr);
  if (geo) { double nx = -std::sin(geo->heading), ny = std::cos(geo->heading); Vec2 w = P.to_world({geo->mid * nx, geo->mid * ny});
    prior_ = std::make_pair(Pose2{w.x, w.y, wrap(P.yaw + geo->heading)}, geo->width); if (b.tel) b.tel->cone_width = geo->width; }
  int ahead = 0; for (auto& q : cones_l) if (q.x > -.05 && q.x < 2.3) ++ahead;
  if (b.tel) { b.tel->cone_n = ahead; b.tel->cone_passed = cones_.passed(); }
  if (in_cones) {   // 완료: 진입 후 1개 이상 통과 + 전방 확정 콘 없음이 clear_m 지속 + 차선 관측 있음
    if (cones_.passed() > passed0_ && ahead == 0) { if (!std::isfinite(clear_odo_)) clear_odo_ = c.odo; }
    else clear_odo_ = kNaN;
    exit_ = std::isfinite(clear_odo_) && c.odo - clear_odo_ >= cc.clear_m && c.road->frame.center.size() > 1;
  }
  // 진입 후: 이번 적합 실패여도 직전 통로(world 고정)가 있고 전방 확정 콘이 남아 있으면 통로 유지 (마지막 한 쌍 구간)
  corridor_ = in_cones ? (geo.has_value() || (prior_ && ahead > 0)) : (geo && !geo->single_row);
  b.cone_corridor = corridor_;
}
bool ConeMission::trigger(const PlanContext& c, const MissionBoard& b) const { return b.cues.confirmed(c_.mission.cone_cues) && c.odo >= block_ && corridor_; }
void ConeMission::enter(const PlanContext& c, MissionBoard&) { gen_.reset(); passed0_ = cones_.passed(); clear_odo_ = kNaN; odo0_ = c.odo; }
MissionResult ConeMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Cones; cap(p, m.v_cone, "cones");
  if (!gen_.ok) cap(p, 0, "cone_no_path");
  if (exit_ || (!corridor_ && c.odo - odo0_ > m.cone_search_max_m)) {
    block_ = c.odo + m.cone_retry_m; b.cues.drop(m.cone_cues); p.path = PathRequest::Lane;
    return {MissionNext::Lane, exit_ ? "cone_exit" : "cone_not_found"};
  }
  return {};
}
std::optional<ActivePath> ConeMission::propose(const PlanContext& c, const MissionPlan&, PlanTelemetry& tel) {
  const RoadFrame* rf = &c.road->frame; RoadFrame cone_road;
  if (prior_) {   // 두 콘 줄 = 주행 경계, 통로 중앙 = 기준선
    const Pose2& w = prior_->first; Vec2 q = c.pose.to_local({w.x, w.y}); Pose2 L{q.x, q.y, wrap(w.yaw - c.pose.yaw)};
    for (double u = -.6; u <= 2.8; u += .05) cone_road.center.push_back(L.to_world({u, 0}));
    cone_road.lanes = {0.}; cone_road.lane_width = prior_->second; cone_road.d_left = prior_->second / 2; cone_road.d_right = -prior_->second / 2;
    rf = &cone_road;
  } else if (!c.road->ok) tel.avoid_reason = "road_stale";
  if (auto w = gen_.step(*rf, c, PathSource::Cones, &tel.avoid_reason)) return make_path(*w, PathSource::Cones, c);
  return std::nullopt;
}

// ================= Branch =================
BranchMission::BranchMission(const DriveConfig& c) : c_(c) { chk_.cfg = c.avoid; chk_.fp = c.fp; }
void BranchMission::reset() { phase_ = "committed"; choice_ = 0; choice_why_.clear(); forget_fork(); veto_.clear(); veto_t_ = -1e18; veto_odo_ = 0; rejected_apex_ = kNaN; rejected_cam_ = false;
  cool_ = -1e18; exit_ = false; outer_w_.clear(); outer_new_ = false; rv_n_ = 0; rv_seen_ = false; ok_t0_ = kNaN;
  done_ = false; hand_w_.clear(); merge_w_.clear(); hand_.clear(); ab_.clear(); ab_odo_ = -1e18; island_w_.clear(); enter_t_ = -1e18; }
Polyline BranchMission::island(const PlanContext& c) const { return to_local(c.pose, island_w_); }
void BranchMission::add_island(const PlanContext& c, const std::vector<Polyline>& legs) {   // 현재 차량좌표 다리 -> world .05 m 표본 (.03 m 중복 제외)
  // 같은 선의 이전 관측(이번 관측 다리의 x 구간 안, 다리에서 kIslandRefresh 이내)은 이번 관측으로 교체: 프레임 간 인식 편차가 합집합으로
  //   쌓여 선이 두꺼워지는 것 방지 (실차 기록 재생에서 같은 다리 관측이 프레임마다 약 .04~.10 m 흩어짐). 이번에 관측하지 못한 구간(부분 유실·근거리)의 기억은 유지
  constexpr double kIslandRefresh = .10;   // [가정] 같은 선 판정 거리 (위 관측 편차 범위)
  std::vector<Polyline> rs; for (auto& g : legs) { Polyline r = resample(g, .05); if (r.size() >= 2) rs.push_back(std::move(r)); }
  if (rs.empty()) return;
  island_w_.erase(std::remove_if(island_w_.begin(), island_w_.end(), [&](const Vec2& w) {
    const Vec2 q = c.pose.to_local(w);
    for (auto& r : rs) {
      double x0 = kInf, x1 = -kInf; for (auto& p : r) { x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); }
      if (q.x >= x0 - .025 && q.x <= x1 + .025 && std::abs(project(r, q).lateral) < kIslandRefresh) return true;
    }
    return false; }), island_w_.end());
  for (auto& r : rs) for (auto& q : r) {
    const Vec2 w = c.pose.to_world(q); bool dup = false;
    for (auto& e : island_w_) if (std::abs(e.x - w.x) < .03 && std::abs(e.y - w.y) < .03) { dup = true; break; }
    if (!dup) island_w_.push_back(w);
  }
}
void BranchMission::perceive(const PlanContext& c, MissionBoard& b) {
  // (R3.1e) BRANCH 중: 외곽선 추적(분기 경로 = 외곽선 안쪽 차로폭/2). 거리 상한 종료 없음 (외곽선 유실 시 기존 경로 유지·안전 기능)
  //   합류 단계(exit) 진입 = 역 V 관측 이력 + 이후 역 V 미관측 + 전방 정상 차선쌍(exit_pair_evidence 전방) 중앙 연결·충돌 검사 통과, kBranchExitHoldS 동안 유지 (R3.1f 그대로)
  // (R3.1i) 합류 단계 = 경로 연속성 판단 (차량 정렬 판단 아님). 차선 후보 = LaneFollow 가 인계 후 실제로 추종할 경로 (차선쌍 중앙 / 한쪽 차선 + 차로폭 /
  //   코너 안쪽선·원호, 합류 단계부터 코너 추적 시작).
  //   - 현재 경로와 차선 후보가 같은 통로(PathArbiter 와 같은 기준: 근거리 공통구간 >= overlap_min, 최대 횡차 <= corridor_tol) -> 차선 후보 자체를 인계 경로로 제출
  //     (인계 후 LANE 의 다음 후보도 같은 통로 -> 경로 급변 없음)
  //   - 아니면 합류 경로 = 현재 경로에서 차선 후보로 hermite 연결(위치·방향·곡률 연속) + 공통 제약(LiDAR + 섬 경계 기억) 차체 영역 검사 통과 경로
  //   - 둘 다 없으면 외곽선 경로 (기존 분기 경로 생성)
  //   승인 = PathArbiter 실제 선택(공통 검증 rollout + 추종 가능성). 인계 경로가 승인된 다음 주기에만 LANE 전환 (finalize)
  exit_ = false; outer_new_ = false; hand_w_.clear(); merge_w_.clear();
  if (c.last_path != PathRequest::Branch || !c.new_lane) return;
  const LaneFrame& f = *c.new_lane; const int s = side() > 0 ? 1 : -1; const double w = c_.lane_width;
  if (phase_ == "exit") {
    if (!b.lane_cand) hand_ = "merge: no_lane_cand";
    else {
      const Polyline L = to_local(c.pose, *b.lane_cand);
      Polyline a; if (c.active && c.active->world.size() > 1) a = to_local(c.pose, c.active->world);
      Overlap ov; double diff = kNaN;
      if (!a.empty() && path_overlap(a, L, ov, 0., c_.arbiter.near_x) && ov.x.back() - ov.x.front() >= c_.arbiter.overlap_min) {
        diff = 0; for (size_t i = 0; i < ov.x.size(); ++i) diff = std::max(diff, std::abs(ov.ya[i] - ov.yb[i]));
      }
      char buf[80];
      if (diff <= c_.arbiter.corridor_tol) { hand_w_ = *b.lane_cand; std::snprintf(buf, sizeof buf, "merge: handover diff=%.2f", diff); }
      else {
        double sb = kNaN; auto q = connect_path(c, L, c.pts, &sb);
        if (q) merge_w_ = to_world(c.pose, *q);
        std::snprintf(buf, sizeof buf, "merge: %s diff=%.2f block=%.2f", q ? "connect" : "no_connect", diff, sb);
      }
      hand_ = buf;
    }
  }
  std::vector<Polyline> legs = legs_now(f, c.pose);
  Polyline prev; if (!outer_w_.empty()) prev = to_local(c.pose, outer_w_);
  const Polyline* o = prev.empty() ? fresh_outer(legs, s) : track_outer(legs, extend_line(resample(prev, .10), .3, 0));
  if (!o) { ok_t0_ = kNaN; return; }   // 외곽선 미확인 프레임: 경로 갱신·종료 판단 보류
  outer_w_ = to_world(c.pose, merge_outer(prev, *o)); outer_new_ = true;
  {   // (R3.1h) 섬 경계 기억 갱신: 외곽선이 아닌 노란 다리 중 외곽선 안쪽 .15 m 이상 (섬 안쪽 경계·반대편 경계) - 관측한 선만 (형상 가정 없음)
    const Polyline ext = extend_line(resample(*o, .10), .5, .8);
    std::vector<Polyline> in; for (auto& g : legs) if (&g != o && length(g) >= .25 && -s * project(ext, g.front()).lateral >= .15) in.push_back(g);
    add_island(c, in);
  }
  if (phase_ == "exit") return;
  auto pair_path = [&]() -> std::optional<Polyline> {   // 전방 차선쌍 중앙(현재 차량좌표) -> 연결·충돌 검사 통과 경로 (합류 단계 진입 판정 전용)
    if (!f.has_left || !f.has_right) return std::nullopt;
    Polyline pc = pair_center(f.left, f.right, w), cen = pc.size() >= 6 ? smooth58(pc) : Polyline{};
    if (cen.size() < 6 || exit_pair_evidence(&f.left, &f.right, cen, w, false).empty()) return std::nullopt;
    double sb = kNaN; auto q = connect_path(c, to_local(c.pose, to_world(f.pose, cen)), c.pts, &sb);
    if (!q || std::isfinite(sb)) return std::nullopt;
    return q;
  };
  const bool rv = reverse_v(legs, *o, s, w);
  rv_n_ = rv ? rv_n_ + 1 : 0; if (rv_n_ >= kReverseVConfirm) rv_seen_ = true;
  const bool q = rv_seen_ && !rv && pair_path().has_value();
  if (!q) ok_t0_ = kNaN; else if (!std::isfinite(ok_t0_)) ok_t0_ = c.t;
  exit_ = q && c.t - ok_t0_ >= kBranchExitHoldS;
}
void BranchMission::observe(const PlanContext& c, MissionBoard& b) {
  const MissionConfig& m = c_.mission; const bool self = is_active(b, "BRANCH");
  // 1) (R3.1h) 방향: A/B 표지판 신뢰도의 거리 창(branch_ab_window_m, 최근 kAbFrames 프레임) 합. 한 방향 합 >= 최소 + 다른 방향 x 비율이면 그 방향,
  //   우세 방향 없음 = 이전 판정 유지 (오래된 오검출은 창 밖으로 자동 배제 -> 최초 확정·변경 같은 기준). 진입 후 잠금, V 없이 branch_cooldown_m 주행 시 해제
  if (c.new_signs && c.odo >= cool_ && !self) {
    double a = 0, bb = 0;
    for (auto& d : b.cues.dets()) { if (has_cls(m.sign_a, d.cls)) a = std::max(a, d.conf); if (has_cls(m.sign_b, d.cls)) bb = std::max(bb, d.conf); }
    if (a > 0 || bb > 0) { ab_.push_back({c.odo, a, bb}); ab_odo_ = c.odo; if (ab_.size() > kAbFrames) ab_.erase(ab_.begin()); }
  }
  ab_.erase(std::remove_if(ab_.begin(), ab_.end(), [&](const std::array<double, 3>& e) { return c.odo - e[0] > m.branch_ab_window_m; }), ab_.end());
  if (!self) {
    double sa = 0, sb = 0; for (auto& e : ab_) { sa += e[1]; sb += e[2]; }
    const char nw = sa >= m.branch_ab_min && sa >= m.branch_ab_ratio * sb ? 'A' : sb >= m.branch_ab_min && sb >= m.branch_ab_ratio * sa ? 'B' : choice_;
    if (nw != choice_) { char buf[64]; std::snprintf(buf, sizeof buf, "%s A%.2f/B%.2f", nw == 'A' ? "A_way" : "B_way", sa, sb); choice_ = nw; choice_why_ = buf; }
    if (choice_ && !fork_confirmed() && c.odo - ab_odo_ > m.branch_cooldown_m) { choice_ = 0; choice_why_.clear(); ab_.clear(); }
  }
  // 섬 경계 기억: 차량 뒤 1 m 밖 점만 삭제 (꼭짓점 통과로 해제하지 않음. 관측한 섬이 실제로 뒤로 지나가야 사라짐)
  island_w_.erase(std::remove_if(island_w_.begin(), island_w_.end(), [&](const Vec2& w) { return c.pose.to_local(w).x < -1.0; }), island_w_.end());
  b.target_side = side(); b.island_w = island_w_; b.branch_merge = self && phase_ == "exit";
  // 2) V: 기본 주행·공통 계획 중 감시 (R3.1h: 장애물·A/B 와 동시). 거부 조건은 V 관측과 독립 (갈림길이 아닌 형상을 V 로 해석하지 않음)
  if (self) return;
  if (c.odo < cool_ || !(is_active(b, "LANE") || is_active(b, "OBSTACLE"))) { forget_fork(); return; }
  std::string veto;
  if (b.obstacle_scene) veto = "obstacle_scene";
  else if (b.obstacle_matched > 0) veto = "obstacle_match";
  if (!veto.empty()) { veto_t_ = c.t; veto_odo_ = c.odo; veto_ = veto; }
  const bool veto_mem = c.t - veto_t_ <= m.branch_veto_s && std::abs(c.odo - veto_odo_) <= m.branch_veto_m;
  if (std::isfinite(rejected_apex_) && c.odo > rejected_apex_ + .5) rejected_apex_ = kNaN;
  if (!c.new_lane) return;
  const LaneFrame& f = *c.new_lane; const double apex = f.odo + f.fork_x;
  // (R3.1d) 카메라 장애물 장면·매칭으로 거부된 꼭짓점은 A/B 방향이 확정되면 거부 기억 해제 (점선쌍 거부는 기존과 같이 유지)
  const bool same_rejected = std::isfinite(apex) && std::isfinite(rejected_apex_) && std::abs(apex - rejected_apex_) <= .30 && !(rejected_cam_ && choice_);
  // (R3.1d) 차로 막힘(lane_blocked)은 V 거부 조건에서 제외: 안전 판단은 trigger 의 분기 경로 충돌 검사가 담당
  //   (꼭짓점 위 표지판 기둥처럼 직진 차로 중앙의 물체가 V 를 영구 거부하던 문제, 실차 run80_20261212_003813)
  // (R3.1d) 점선쌍이 보여도 V 꼭짓점(노란선 최소 x 점)이 그 점선쌍 사이(자차 차로 안)에 관측되면 거부하지 않음
  //   (3차로 중앙 차로 갈림, 실차 run80_20261212_003813). 꼭짓점이 점선쌍 밖에서 관측되면 기존과 같이 거부,
  //   꼭짓점 노란선이 아직 안 보이면(시야 끝) 이 프레임은 V 판단 보류(누적·거부 없음)
  bool tip_seen = false, dash_out = false, dash_wait = false;
  if (std::isfinite(f.fork_x) && dash_pair(f.observed, c_.lane_width)) {
    const bool between = apex_between_dash_pair(f.observed, c_.lane_width, f.fork_x, &tip_seen);
    dash_out = !between && tip_seen; dash_wait = !between && !tip_seen;
  }
  const char* now_veto = veto_mem ? veto_.c_str() : same_rejected ? "same_apex_rejected"
                         : dash_out ? "dash_pair" : nullptr;
  if (now_veto) {
    // (R3.1d) 같은 꼭짓점 거부 기억 종류: 카메라 장애물 거부(rejected_cam_) 는 A/B 방향 확정 시 해제 -> 거부 기억(branch_veto_s/m) 만료 후
    //   같은 꼭짓점도 V 를 처음부터(fork_confirm 프레임) 다시 확인. 방향 미확정이면 기존과 같이 꼭짓점 통과까지 거부
    //   (장애물 구간 V 오인 후 꼭짓점 앞 정지 방지, test_branch fork_false_obstacle_entry). 진입 안전은 분기 경로 충돌 검사가 판단
    if (std::isfinite(apex)) {
      if (!same_rejected) { b.reason = std::string("fork_rejected:") + now_veto; rejected_cam_ = veto_mem; }
      rejected_apex_ = apex;
    }
    forget_fork(); return;
  }
  if (dash_wait) return;
  if (std::isfinite(f.fork_x)) {
    ++fork_n_; apex_odo_ = apex;
    if (fork_confirmed()) {   // (R3.1h) 확인된 V: 분기 V 쌍 다리(근거리 끝점이 꼭짓점 부근)를 섬 경계로 기억 (A/B 미확정이어도 침범 금지)
      std::vector<Polyline> legs = legs_now(f, c.pose); const double ax = c.pose.to_local(f.pose.to_world({f.fork_x, 0.})).x;
      std::vector<Polyline> vl; for (auto& g : legs) for (auto& h : legs) if (&g < &h && std::abs(g.front().x - ax) <= .25 && near_v_pair(g, h)) { vl.push_back(g); vl.push_back(h); }
      add_island(c, vl);
    }
  }
  else if (!fork_confirmed() || c.odo > apex_odo_ + .5) forget_fork();   // 확정 V 는 꼭짓점이 시야(BEV 0.45 m) 밖으로 가까워져도 꼭짓점 통과 전까지 유지
}

std::optional<Polyline> BranchMission::outer_now(const PlanContext& c) const {
  // (R3.1e) 추적 중인 외곽선(world) -> 현재 차량좌표. 추적 이력이 없으면(진입 전) 최근 차선 프레임에서 처음 외곽선 선택
  if (!outer_w_.empty()) return to_local(c.pose, outer_w_);
  if (!c.last_lane) return std::nullopt;
  std::vector<Polyline> legs = legs_now(*c.last_lane, c.pose);
  const Polyline* o = fresh_outer(legs, side() > 0 ? 1 : -1);
  if (!o) return std::nullopt;
  return *o;
}
std::optional<Polyline> BranchMission::branch_path(const PlanContext& c, const Polyline* pts, double* s_first) const {
  // (R3.1e) A: 왼쪽 외곽선, B: 오른쪽 외곽선에서 안쪽 차로폭/2 (기존 inner_reference, smooth58 평활 포함) + 기존 경로 연결
  if (s_first) *s_first = kNaN;
  auto o = outer_now(c);
  if (!o) return std::nullopt;
  Polyline r = inner_reference(*o, side() > 0 ? 1 : -1, c_.lane_width / 2);
  if (!usable_path(r, .5, 6)) return std::nullopt;
  return connect_path(c, r, pts, s_first);
}
std::optional<Polyline> BranchMission::connect_path(const PlanContext& c, Polyline b, const Polyline* pts, double* s_first) const {
  // 기준선 b(현재 차량좌표) + 끝 접선 연장 .6 m. 기존 경로에서 hermite_bridge 연결(곡률·곡률 변화율 검사), 연결 끝점은 가까운 점부터.
  //   pts 가 있으면 기존 충돌 검사(path_blocked)를 통과하는 첫 연결, 없으면 첫 연결 가능 경로
  if (s_first) *s_first = kNaN;
  if (!c.last_lane || b.size() < 4) return std::nullopt;
  { size_t n = b.size(); Vec2 d = b[n - 1] - b[n - 4]; double L = norm(d);
    if (L > 1e-3) for (double e = .05; e <= .6 + 1e-9; e += .05) b.push_back(b[n - 1] + d * (e / L)); }
  Polyline a;
  if (c.active && c.active->world.size() > 1) a = to_local(c.pose, c.active->world);
  else if (c.last_lane->center.size() > 1) a = to_local(c.pose, to_world(c.last_lane->pose, c.last_lane->center));
  int i = -1; for (int k = 1; k + 1 < int(a.size()); ++k) if (a[k].x >= .06) { i = k; break; }
  if (i < 0) return std::nullopt;
  // 기존 경로가 차량 앞(BEV 시작 약 .5 m)부터 시작하면 차량 위치·방향(차량좌표 원점)에서 연결 시작: 횡이동을 앞당겨 꼭짓점 기둥·섬과 이격 확보.
  //   충돌 검사 구간은 기존과 같게 유지 (기존 경로 시작점부터 blocked_ahead: 연결 시작을 당겨도 검사 거리가 줄지 않도록)
  double ahead = c_.blocked_ahead;
  if (a[i].x > .20) { ahead += a[i].x; Polyline s{{-.05, 0.}, {.06, 0.}, {.12, 0.}}; for (auto& q : a) if (q.x > .30) s.push_back(q); a = s; i = 1; }
  double s_first0 = kNaN; const Polyline isl = island(c);
  for (int j = 1; j + 1 < int(b.size()); ++j) {
    if (b[j].x < a[i].x + .30) continue;
    for (double scale : {1., 1.15, .85}) {
      Polyline mid;
      if (!hermite_bridge(a, i, b, j, std::max(.10, c.speed), c_.arbiter.k_rate, scale, mid, 2.5)) continue;
      Polyline p(a.begin(), a.begin() + i); p.insert(p.end(), mid.begin(), mid.end()); p.insert(p.end(), b.begin() + j + 1, b.end());
      bool back = false; for (size_t q = 1; q < p.size(); ++q) if (p[q].x - p[q - 1].x < -.025) back = true;
      if (back || !usable_path(p, .5, 8)) continue;
      // (R3.1h) 공통 제약(LiDAR + 섬 경계) 차체 영역 검사 통과 연결만 반환 (막힌 연결은 반환하지 않음, 첫 막힘 거리만 기록)
      const double sb = pts ? shape_block(p, *pts, &isl, c_.fp, c_.avoid.margin, c_.avoid.edge_margin + .01, ahead) : kInf;
      if (!std::isfinite(sb)) return p;
      if (!std::isfinite(s_first0)) s_first0 = sb;
      break;
    }
  }
  if (s_first) *s_first = s_first0;
  return std::nullopt;
}
bool BranchMission::branch_clear(const PlanContext& c, double* s_first) const {
  // 분기 경로 생성 + 그 경로 기준 기존 충돌 검사(path_blocked, blocked_half 그대로). 막힌 첫 지점(s_first)은 안내용
  if (s_first) *s_first = kNaN;
  if (!c.last_lane || !c.pts) return false;
  double sb = kNaN;
  auto q = branch_path(c, c.pts, &sb);
  if (s_first) *s_first = sb;
  return q.has_value();
}
bool BranchMission::trigger(const PlanContext& c, const MissionBoard&) const {
  // (R3.1d B안) V 확정 + 방향 확정 -> 분기 경로 생성 -> 그 경로 기준 기존 충돌 검사 통과 시 진입 (직진 차로 막힘 lane_blocked 는 사용하지 않음)
  return fork_confirmed() && choice_ && branch_clear(c);
}
void BranchMission::enter(const PlanContext& c, MissionBoard& b) {
  // (R3.1e) 진입 검사와 같은 외곽선으로 추적 시작, 종료 판정 상태 초기화
  phase_ = "committed"; forget_fork(); outer_w_.clear(); rv_n_ = 0; rv_seen_ = false; ok_t0_ = kNaN; hand_w_.clear(); hand_.clear(); done_ = false; enter_t_ = c.t;
  if (auto o = outer_now(c)) outer_w_ = to_world(c.pose, *o);
  b.reason = std::string("fork_and_sign ") + choice_ + " " + choice_why_;
}
void BranchMission::annotate(const PlanContext&, const MissionBoard&, MissionPlan& p) const {
  p.branch_side = side();
}
void BranchMission::advise_idle(const PlanContext& c, const MissionBoard& b, MissionPlan& p) const {
  const MissionConfig& m = c_.mission;
  if (fork_n_ <= 0) return;
  cap(p, m.v_branch, "branch_approach");
  if (!fork_confirmed()) return;
  // (R3.1d B안) 방향 확정이어도 분기 경로가 막혀 있으면 방향 미확인과 같은 감속 -> 꼭짓점 앞 정지, 매 주기 재검사(trigger)
  double s_blk = kNaN;
  if (choice_) {
    if (branch_clear(c, &s_blk)) return;
    // (R3.1h) 공통 계획 중 목표 영역(섬 확인 시 필수) 종단 경로가 있으면 정지 대신 탐색 속도로 진행 (도달 가능 여부 = 실제 DP 경로 존재)
    if (is_active(b, "OBSTACLE") && b.goal_state == 1) { cap(p, m.v_branch_search, "branch_goal_plan"); return; }
    cap(p, m.v_branch_search, "branch_path_blocked");
    StopTarget st{true, apex_odo_ - m.front_x - m.branch_stop_gap, m.v_branch_search, false, "branch_path_blocked"};
    if (st.stop_odo - c.odo <= m.stop_coast_m) { st.hold = true; p.hold_brake = c.speed <= m.stopped_speed; }
    stop_at(p, st);
    char buf[96]; std::snprintf(buf, sizeof buf, "branch: %c path blocked s=%.2f, stop before apex and replan", choice_, s_blk); p.info = buf;
    return;
  }
  // 방향 미확인: 임의 선택 없이 감속 접근 -> 꼭짓점 앞 정지 -> 정지 상태에서 표지판 재탐색 (확인되면 trigger 로 진입)
  cap(p, m.v_branch_search, "branch_no_sign");
  StopTarget st{true, apex_odo_ - m.front_x - m.branch_stop_gap, m.v_branch_search, false, "branch_no_sign"};
  if (st.stop_odo - c.odo <= m.stop_coast_m) { st.hold = true; p.hold_brake = c.speed <= m.stopped_speed; }
  stop_at(p, st); p.info = "branch: fork confirmed, waiting A/B sign";
}
MissionResult BranchMission::update(const PlanContext& c, MissionBoard& b, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  if (phase_ == "committed") {
    p.path = PathRequest::Branch; cap(p, m.v_branch, "branch");
    if (exit_) { phase_ = "exit"; hand_w_.clear(); hand_.clear(); done_ = false; b.reason = "branch_merge"; }
  } else if (phase_ == "exit") {
    // (R3.1f) 종료 단계: 합류 경로 추종. (R3.1i) 인계 경로가 직전 주기 PathArbiter 에 실제 승인된 경우만 기본 주행 전환 (승인 경로 그대로 LANE 이 유지)
    p.path = PathRequest::Branch; cap(p, m.v_branch, "branch_exit");
    if (!hand_.empty()) p.info = hand_;
    const bool done = done_; done_ = false;
    if (done) {
      p.path = PathRequest::Lane;
      cool_ = c.odo + m.branch_cooldown_m; choice_ = 0; choice_why_.clear(); ab_.clear(); b.cues.drop(cat_cls(m.sign_a, m.sign_b)); phase_ = "committed";
      outer_w_.clear(); rv_n_ = 0; rv_seen_ = false; ok_t0_ = kNaN; hand_w_.clear(); hand_.clear();
      return {MissionNext::Lane, "branch_done"};
    }
  }
  return {};
}
std::optional<ActivePath> BranchMission::propose(const PlanContext& c, const MissionPlan& p, PlanTelemetry&) {
  // (R3.1e) 이번 차선 프레임에서 외곽선 추적 성공 시만 새 경로 (실패 프레임: keep -> 기존 경로 유지, 만료 시 기존 path_lost 안전 처리)
  // (R3.1i) 합류 단계: 인계 경로(차선 후보, 기본 주행 경로 출처) > 합류 경로(차선 후보 연결) > 외곽선 경로. 검증 = BranchMission::verify(LiDAR + 섬) + 추종 가능성
  if (phase_ == "exit" && !hand_w_.empty()) return make_path(hand_w_, PathSource::Lane, c);
  if (phase_ == "exit" && !merge_w_.empty()) return make_path(merge_w_, PathSource::Branch, c);
  if (!c.last_lane || !c.new_lane || !outer_new_) return std::nullopt;
  (void)p;   // 방향 = side() (annotate 의 branch_side 와 같은 값)
  auto q = branch_path(c, c.pts);   // 외곽선 offset + 기존 경로 연결 (진입 검사와 같은 생성, 공통 제약 통과 연결만)
  if (!q) return std::nullopt;
  return make_path(to_world(c.pose, *q), PathSource::Branch, c);
}
bool BranchMission::keep(const PlanContext& c, const MissionPlan& p, ActivePath& cur) const {   // (R3.1h) 유지 경로도 공통 검증
  // 진입 직후(새 차선 프레임 전): 직전 미션의 확정 경로(공통 계획 경로 등, 승인 시각이 오래됐을 수 있음)를 진입 시각 기준 같은 유지 시간으로 유지
  return cur.world.size() > 1 && path_ahead(cur, c.pose) >= .25 && c.t - std::max(cur.stamp, enter_t_) <= c_.lane_hold_s && verify(c, p, to_local(c.pose, cur.world));
}
bool BranchMission::verify(const PlanContext& c, const MissionPlan&, const Polyline& local) const {
  // (R3.1h) 신규·유지·G2 연결 공통: 실제 추종 rollout + 차체 영역 1.0 m (LiDAR 전체 = 여유 margin, 섬 경계선 기억 = 도로 경계 허용(edge_margin+.01); CorridorPlanner::verify, 갈림길 = 도로 모델 경계 생략)
  if (!usable_path(local, .50, 6)) return false;
  std::string why; double mc;
  const Polyline isl = island(c);
  return chk_.verify(RoadFrame{}, local, *c.pts, c.k, std::max(c.speed, .2), 1.0, &mc, &why, &isl);
}
void BranchMission::finalize(const PlanContext& c, const ActivePath& next, MissionPlan&) const {
  if (phase_ == "exit" && next.source == PathSource::Lane && next.stamp == c.t) done_ = true;   // 인계 경로가 이번 주기 실제 승인된 경우만 전환
}

// ================= Parking =================
ParkingMission::ParkingMission(const DriveConfig& c) : c_(c) {}
void ParkingMission::reset() { seen_ = false; step_ = 0; step_odo0_ = 0; pause_t_ = kNaN; }
void ParkingMission::observe(const PlanContext&, MissionBoard& b) {
  const MissionConfig& m = c_.mission; seen_ = false;
  if (b.cues.confirmed(m.parking_cues))
    for (auto& d : b.cues.dets()) if (has_cls(m.parking_cues, d.cls) && std::isfinite(d.x) && d.x <= m.parking_trigger_x && d.conf >= m.min_conf) seen_ = true;
}
void ParkingMission::enter(const PlanContext& c, MissionBoard&) { step_ = 0; step_odo0_ = c.odo; pause_t_ = kNaN; }
MissionResult ParkingMission::update(const PlanContext& c, MissionBoard&, MissionPlan& p) {
  const MissionConfig& m = c_.mission;
  p.path = PathRequest::Parking;
  if (step_ >= m.parking_steps.size()) return {MissionNext::Done, "parking_done"};
  auto st = m.parking_steps[step_]; p.steer_override_us = int(st[0]);
  if (std::isfinite(pause_t_)) {
    cap(p, 0, "parking_pause"); p.hold_brake = true;
    if (c.t - pause_t_ >= .5 && c.speed <= m.stopped_speed) { pause_t_ = kNaN; ++step_; step_odo0_ = c.odo; }
    return {};
  }
  double fx = kInf; const double half = c_.fp.half;   // 전진 단계: 차폭 띠 전방 최근접 점
  for (auto& q : *c.pts) if (q.x > 0 && std::abs(q.y) <= half + .03) fx = std::min(fx, q.x);
  bool done = std::abs(c.odo - step_odo0_) >= std::abs(st[2]);
  if (st[1] > 0 && std::isfinite(fx) && fx < m.front_x + m.parking_front_stop_m) done = true;
  if (done) { cap(p, 0, "parking_step_done"); p.hold_brake = st[1] > 0; pause_t_ = c.t; }
  else { p.v_cap = st[1]; p.cap_source = "parking_step"; }   // 후진(음수) 허용: 주차 단계만 (안전검사·속도계획은 공통)
  return {};
}
}  // namespace tt02
