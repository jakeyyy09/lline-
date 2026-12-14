#include "tt02_core/mission_api.hpp"

namespace tt02 {
namespace {
// 인식 프레임 -> 현재 차량좌표 도로 모델 (최신 관측 1프레임, 장거리 world 지도 사용 안 함)
RoadFrame road_from_lane(const LaneFrame& f, const Pose2& now, double lane_width) {
  RoadFrame r;
  r.lane_width = lane_width;
  Polyline ctr = smooth_path(f.center);  // 인식 점 잡음 제거 (곡률 보존 국부 2차 회귀): 계획 기준선
  if (ctr.size() < 2) return r;
  // 중심선을 차량 뒤 0.4 m 까지 접선 연장
  Vec2 a = ctr[0], b = ctr[std::min<size_t>(3, ctr.size() - 1)];
  Vec2 t = b - a;
  double L = norm(t);
  if (L > 1e-6) {
    t = t * (1 / L);
    Polyline ext;
    for (double u = .40 + a.x; u > .02; u -= .05) ext.push_back(a - t * u);
    ext.insert(ext.end(), ctr.begin(), ctr.end());
    ctr = ext;
  }
  r.center = to_local(now, to_world(f.pose, ctr));
  // 관측 차선의 횡위치 (촬영 좌표에서 계산: 형상 동일)
  std::vector<std::pair<double, int>> offs;  // (횡위치, 경계 근거: 1 노란선 / 0 흰 점선 / -1 미상)
  auto line_off = [&](const Polyline& ln) {
    std::vector<double> v;
    for (auto& p : ln)
      if (p.x > .45 && p.x < 1.3) {
        Projection q = project(f.center.size() > 1 ? ctr : f.center, p);
        v.push_back(q.lateral);
      }
    if (v.size() < 3) return kNaN;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  for (auto& o : f.observed) {
    double d = line_off(o.xy);
    if (std::isfinite(d)) offs.push_back({d, o.kind == 'Y' ? 1 : 0});
  }
  // 자차 차로 경계가 흰 점선(yellow == 0)이면 그 너머는 차로 (점선 = 차로 구분선). 노란선·미상(-1)은 경계로만 사용
  // (보수적)
  const double ol = f.has_left ? line_off(f.left) : kNaN, orr = f.has_right ? line_off(f.right) : kNaN;
  if (std::isfinite(ol)) offs.push_back({f.left_yellow == 0 ? ol + lane_width : ol, f.left_yellow});
  if (std::isfinite(orr)) offs.push_back({f.right_yellow == 0 ? orr - lane_width : orr, f.right_yellow});
  double dl = lane_width / 2, dr = -lane_width / 2;
  for (auto& o : offs) {
    dl = std::max(dl, o.first);
    dr = std::min(dr, o.first);
  }
  // (R3.1h) 바깥 경계 근거: 경계(.08 m 이내)에 노란선 관측이 있으면 1, 관측선만 있으면 0, 관측 없음 -1 (목표 차로
  // 도달의 긍정 근거)
  for (auto& o : offs) {
    if (o.first >= dl - .08) r.edge_left = std::max(r.edge_left, o.second == 1 ? 1 : 0);
    if (o.first <= dr + .08) r.edge_right = std::max(r.edge_right, o.second == 1 ? 1 : 0);
  }
  r.d_left = dl;
  r.d_right = dr;  // 관측된 가장 바깥 차선까지만 주행 가능 (보수적)
  for (double l = 0; l <= dl - lane_width / 2 + .05; l += lane_width) r.lanes.push_back(l);
  for (double l = -lane_width; l >= dr + lane_width / 2 - .05; l -= lane_width) r.lanes.push_back(l);
  return r;
}
}  // namespace

LocalScene LocalScene::build(const LaneFrame* last, const Pose2& P, double odo, double now, const Polyline& pts,
                             const DriveConfig& c) {
  LocalScene r;
  r.observed = pts;
  r.occupied = pts;
  r.ok = last && now >= last->stamp && now - last->stamp <= c.road_max_age && std::abs(odo - last->odo) <= c.road_max_m;
  if (r.ok) r.frame = road_from_lane(*last, P, c.lane_width);
  r.ok = r.ok && r.frame.center.size() > 1;
  if (r.ok) {
    Projection pv = project(r.frame.center, {0, 0});
    r.heading = pv.heading;
    double bd = kInf;
    for (double l : r.frame.lanes)
      if (std::abs(l - pv.lateral) < bd) {
        bd = std::abs(l - pv.lateral);
        r.lane_d = l;
      }
    // Keep the measured station over the full preview. The diagnostic
    // blocked flag retains its shorter threshold.
    LatticeSearch::lane_blocked(r.frame, pts, r.lane_d, std::max(c.blocked_ahead, c.corridor_ahead),
                                c.blocked_half, &r.block_s);
    r.blocked = r.block_s < c.blocked_ahead;
  }
  return r;
}

// ---------------- CueFilter (Mission._filter_dets) ----------------

LocalScene SceneHistory::update(const LaneFrame* lane, const ScanFrame* scan, const Pose2& pose, double odo, double now,
                                const DriveConfig& cfg) {
  auto fresh = [&](const ScanFrame& s) {
    return s.pose_ok && s.stamp <= now && now - s.stamp <= cfg.safety.max_scan_age &&
           s.n_beams >= cfg.safety.min_beams && s.n_valid >= cfg.safety.min_valid;
  };
  const bool valid = scan && fresh(*scan);
  Polyline current;
  if (valid) {
    if (!last_ || scan->stamp > last_->stamp) {
      previous_ = std::move(last_);
      last_ = *scan;
    }
    current = to_local(pose, to_world(scan->pose, scan->pts));
  }
  auto scene = LocalScene::build(lane, pose, odo, now, current, cfg);
  scene.scan_fresh = valid;
  // Occlusion is not evidence of free space. Retain one earlier scan, never
  // use its returns to confirm a new detection or to authorize stale motion.
  if (valid && previous_ && fresh(*previous_) && previous_->stamp < scan->stamp) {
    for (auto q : previous_->pts) scene.occupied.push_back(pose.to_local(previous_->pose.to_world(q)));
  }
  if (!scene.ok)
    consistent_ = 0;
  else if (lane->stamp != lane_stamp_) {
    double heading = wrap(pose.yaw + scene.heading);
    double width = scene.frame.d_left - scene.frame.d_right;
    bool coherent = lane->stamp > lane_stamp_ && lane->stamp - lane_stamp_ < cfg.lane_max_age &&
                    std::abs(wrap(heading - heading_)) < .20 && std::abs(width - width_) < cfg.lane_width * .6;
    consistent_ = coherent ? std::min(3, consistent_ + 1) : 1;
    heading_ = heading;
    width_ = width;
    lane_stamp_ = lane->stamp;
  }
  scene.stable = consistent_ >= 3;
  return scene;
}
}  // namespace tt02
