#include "tt02_core/mission_api.hpp"
#include <tuple>

namespace tt02 {
namespace {
// Same near-field chord for native and repaired guides. Never include the
// reconstructed outgoing arm in an incoming direction measurement.
Vec2 incoming(const Polyline& ctr) {
  for (size_t j=1; j<ctr.size(); ++j)
    if (norm(ctr[j]-ctr.front()) >= .50) return ctr[j]-ctr.front();
  return ctr.size()>1 ? ctr.back()-ctr.front() : Vec2{};
}

// 차로 후보: 자차 차로(0) + 주행 가능 범위 [dr, dl] 안의 이웃 차로 중심 (흰 점선 = 차로 구분선)
std::vector<double> lanes_between(double dl, double dr, double w) {
  std::vector<double> out;
  for (double l = 0; l <= dl - w / 2 + .05; l += w) out.push_back(l);
  for (double l = -w; l >= dr + w / 2 - .05; l -= w) out.push_back(l);
  return out;
}
// 자차 차로와 그 차로 전방 점유 (기록용 진단값)
void locate(LocalScene& r, const Polyline& pts, const DriveConfig& c) {
  Projection pv = project_road(r.frame.center, {0, 0});
  r.heading = pv.heading;
  double bd = kInf;
  for (double l : r.frame.lanes)
    if (std::abs(l - pv.lateral) < bd) {
      bd = std::abs(l - pv.lateral);
      r.lane_d = l;
    }
  // Keep the measured station over the full preview. The diagnostic
  // blocked flag retains its shorter threshold.
  LatticeSearch::lane_blocked(r.frame, pts, r.lane_d, std::max(c.blocked_ahead, c.corridor_ahead), c.blocked_half,
                              &r.block_s);
  r.blocked = r.block_s < c.blocked_ahead;
}

// 인식 프레임 -> 현재 차량좌표 도로 모델 (최신 관측 1프레임, 장거리 world 지도 사용 안 함)
RoadFrame road_from_lane(const LaneFrame& f, const Pose2& now, double lane_width) {
  RoadFrame r;
  r.lane_width = lane_width;
  Polyline ctr = smooth_path(f.center);  // 인식 점 잡음 제거 (곡률 보존 국부 2차 회귀): 계획 기준선
  // A missing guide must not erase a continuous physical side. Use a
  // coarse inward normal only for scoring; the measured curve stays intact.
  if (ctr.size() < 2 && f.has_left != f.has_right) {
    const auto& edge = f.has_left ? f.left : f.right;
    if ((f.has_left ? f.left_yellow : f.right_yellow) == 1 && edge.size() >= 8 && all_finite(edge)) {
      auto line = smooth_path(edge);
      for (size_t i = 0; i < line.size(); ++i) {
        auto t = line[std::min(i + 2, line.size() - 1)] - line[i > 2 ? i - 2 : 0];
        if (norm(t) < 1e-6) continue;
        auto q = line[i] + Vec2{-t.y, t.x} * ((f.has_left ? -.5 : .5) * lane_width / norm(t));
        if (ctr.empty() || dot(q - ctr.back(), t) > 0) ctr.push_back(q);
      }
    }
  }
  if (ctr.size() < 2) return r;
  // 중심선을 차량 뒤 0.4 m 까지 접선 연장. (R4.0d) 방향은 시작점에서 .5 m 이상 떨어진 첫 점 기준 [가정]
  //   (첫 4점 기준은 근거리 평활 굴곡을 따라 차량 방위·횡위치를 크게 왜곡: 044452 -0.55 rad vs 전방 +0.13 rad)
  Vec2 a = ctr.front();
  Vec2 t = norm(f.approach)>1e-6 ? f.approach : incoming(ctr);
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
        Projection q = project_road(ctr, p);
        v.push_back(q.lateral);
      }
    if (v.size() < 3) return kNaN;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
  };
  // (R4.0d) 같은 흰 점선 조각 연결 후 기존 중앙값 계산 (R4.1 join_dashes 로 공용화)
  const std::vector<ObservedLine> obs = join_dashes(f.observed);
  for (auto& o : obs) {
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
  r.lanes = lanes_between(dl, dr, lane_width);
  return r;
}
}  // namespace

void LocalScene::repair_guide(LaneFrame& f, double width) {
  // Repair only a truncated, one-sided offset. Keep the old near-field
  // direction separate: the new far arm must not steer the rear extension.
  if (f.has_left != f.has_right) {
    const auto& side = f.has_left ? f.left : f.right;
    // A sharp bend may be reported as two adjacent yellow components.
    // Use a unique forward continuation for guidance only, never to
    // manufacture observed paint across a gap or disambiguate a fork.
    const Polyline* next = nullptr;
    if (side.size() >= 8 && (f.has_left ? f.left_yellow : f.right_yellow)==1) {
      const Vec2 u = side.back()-side[side.size()-5];
      for (const auto& line : f.observed) {
        if (line.kind!='Y' || line.xy.size()<5) continue;
        const Vec2 gap=line.xy.front()-side.back(), v=line.xy[4]-line.xy.front();
        if (norm(gap)>.06 || dot(u,gap)<=0 || dot(v,gap)<=0 || dot(u,v)<=0) continue;
        if (next) { next=nullptr; break; }
        next=&line.xy;
      }
    }
    if (next || length(f.center) + width/2 < length(side)) {
      Polyline guide=side;
      if (next) guide.insert(guide.end(),next->begin(),next->end());
      auto repaired = unfold_offset(guide, (f.has_left ? -.5 : .5)*width);
      if (length(repaired) > length(f.center)) {
        // Preserve the R4.0d 0.5 m chord when the incoming arm supports it.
        const bool long_arm = f.center.size() > 1 && norm(f.center.back()-f.center.front()) >= .50;
        if (!long_arm) {
          f.approach = incoming(smooth_path(f.center));
          // No pre-repair guide: use the measured incoming paint only.
          if (norm(f.approach)<1e-6) f.approach = side[6]-side.front();
        }
        f.center = std::move(repaired);
      }
    }
  }
}

LocalScene LocalScene::build(const LaneFrame* last, const Pose2& P, double odo, double now, const Polyline& pts,
                             const DriveConfig& c) {
  LocalScene r;
  r.observed = pts;
  r.occupied = pts;
  r.ok = last && now >= last->stamp && now - last->stamp <= c.road_max_age && std::abs(odo - last->odo) <= c.road_max_m;
  if (r.ok) r.frame = road_from_lane(*last, P, c.lane_width);
  r.ok = r.ok && r.frame.center.size() > 1;
  if (r.ok) locate(r, pts, c);
  return r;
}

namespace {
// Measure in the scan frame. No-return holes may be bridged only with clear
// support on BOTH sides. Never interpolate behind an actual return.
enum class RayTest { ReplaceMemory, CheckFront };
bool ray_support(const ScanFrame& s, Vec2 world, RayTest test, double gap = 0, bool* inferred = nullptr) {
  const int n = int(s.rays.size());
  const double step = std::abs(s.angle_step);
  if (!n || !(step > 1e-6) || !std::isfinite(s.first_angle)) return false;
  Vec2 q = s.pose.to_local(world) - s.origin;
  double angle = wrap(std::atan2(q.y,q.x) - s.first_angle);
  if (s.angle_step < 0) angle = -angle;
  if (angle < 0) angle += 2*kPi;
  // Logged angle increments are rounded to 4 decimals. Preserve the gap
  // between the last and first beam, rather than wrapping onto a later ray.
  const double seam = 2*kPi-(n-1)*step;
  const bool full = std::abs(seam-step) <= std::max(2*step,n*.00005);
  int i = int(std::round(angle/step));
  if (full && i >= n) i = 2*kPi-angle < angle-(n-1)*step ? 0 : n-1;
  auto range = [&](int j) {
    if (full) j = (j % n + n) % n;
    return j >= 0 && j < n ? double(s.rays[j]) : 0.;
  };
  const double r = norm(q);
  if (test == RayTest::ReplaceMemory) {
    // A matching new sample replaces the remembered one. Otherwise require
    // three positive rays beyond the old point before erasing it.
    if (std::abs(range(i)-r) < .01 && std::abs(wrap(angle-i*step))*r < .01) return true;
    return range(i) > r+.03 && range(i-1) > r+.03 && range(i+1) > r+.03;
  }
  if (range(i) > 0) return range(i) > r;
  if (inferred) *inferred = true;
  // In the five recordings even open approaches lose up to 24 half-degree
  // beams at p95. Limit interpolation by physical width AND angular extent.
  const int span = int(std::min(.30, gap/std::max(.01,r))/step);
  int used = 0;
  double support = kInf;
  for (int dir : {-1,1}) {
    int j = 1;
    while (j <= span && !range(i+dir*j)) ++j;
    if (j > span || range(i+dir*j) <= r+.03) return false;
    support = std::min(support, range(i+dir*j)-r);
    used += j;
  }
  // Near a depth discontinuity only interpolate sub-margin dropouts.
  return used <= span && (support > .50 || used*step*r <= .03);
}

// Compare the same physical cross sections, independent of the selected lane.
bool coherent(const RoadFrame& old, const RoadFrame& cur) {
  if (old.center.size()<2 || cur.center.size()<2) return false;
  for (double x : {.30,.60,.90}) {
    Projection a = project_road(old.center,{x,0}), b = project_road(cur.center,{x,0});
    if (std::abs(wrap(a.heading-b.heading)) > .20 ||
        std::abs((old.d_left-a.lateral)-(cur.d_left-b.lateral)) > .12 ||
        std::abs((old.d_right-a.lateral)-(cur.d_right-b.lateral)) > .12) return false;
  }
  return true;
}
}  // namespace

double LocalScene::visible(const ScanFrame& scan, const Pose2& pose, const std::vector<Pose2>& poses,
                           const Footprint& fp, double margin, const ScanFrame* previous, bool starting) {
  double dist = 0;
  for (size_t i=0; i<poses.size(); ++i) {
    const Pose2 p = pose.compose(poses[i]);
    for (int j=-4; j<=4; ++j) {
      Vec2 edge = p.to_world({fp.front+margin,(fp.half+margin)*j/4.});
      // A shorter return or unknown sector always limits the current prefix.
      // An interpolated gap may reopen only with independent support at
      // the same physical point. When starting, require the same prefix in both scans.
      bool inferred = false;
      if (!ray_support(scan,edge,RayTest::CheckFront,fp.half+margin,&inferred)) return dist;
      if ((starting || inferred) && previous && !ray_support(*previous,edge,RayTest::CheckFront,fp.half+margin))
        return dist;
    }
    if (i) dist += std::hypot(poses[i].x-poses[i-1].x, poses[i].y-poses[i-1].y);
  }
  return dist;
}

LocalScene SceneHistory::update(const LaneFrame* lane, const ScanFrame* scan, const Pose2& pose, double odo, double now,
                                const DriveConfig& cfg) {
  const bool valid = scan && scan->pose_ok && scan->stamp <= now && now-scan->stamp <= cfg.safety.max_scan_age &&
                     scan->n_beams >= cfg.safety.min_beams && scan->n_valid >= cfg.safety.min_valid;
  Polyline current;
  if (valid) {
    current = to_local(pose,to_world(scan->pose,scan->pts));
    if (scan->stamp > scan_stamp_) {
      previous_scan_ = std::move(last_scan_);
      last_scan_ = *scan;
      last_scan_->pts.clear();
      scan_stamp_ = scan->stamp;
      memory_.erase(std::remove_if(memory_.begin(),memory_.end(),[&](const Return& p) {
        return now-p.stamp > .60 || ray_support(*scan,p.world,RayTest::ReplaceMemory);
      }),memory_.end());
      for (auto q : scan->pts) memory_.push_back({scan->pose.to_world(q),scan_stamp_});
    }
  }
  auto build = [&](const LaneFrame* f) { return LocalScene::build(f,pose,odo,now,current,cfg); };
  auto scene = build(lane);
  // Commit a new geometry only after three different, coherent observations.
  // A jump never updates the baseline against which the next frame is judged.
  if (scene.ok && (!pending_ || lane->stamp > pending_->stamp)) {
    bool follows = pending_ && lane->stamp-pending_->stamp < cfg.lane_max_age &&
                   coherent(road_from_lane(*pending_,pose,cfg.lane_width),scene.frame);
    consistent_ = follows ? std::min(3, consistent_+1) : 1;
    pending_ = *lane;
    bool accept = consistent_ >= 3;
    if (accepted_ && std::abs(odo-accepted_->odo) <= cfg.road_max_m) {
      // Compare at the same rear axle in the current pose, not the two
      // camera origins. A new forward bend need not match the old preview.
      const auto old = road_from_lane(*accepted_,pose,cfg.lane_width);
      const auto a = project_road(old.center,{});
      const double travel = std::abs(odo-accepted_->odo);
      const double turn = travel * std::max(std::abs(kKMin),std::abs(kKMax));
      auto compatible = [&](const RoadFrame& frame) {
        const auto b = project_road(frame.center,{});
        // A lane-index change needs a matching physical edge. A whole
        // lane jump on a single lane cannot be hidden by wrapping.
        const double delta = a.lateral-b.lateral;
        const bool same_edge = (old.edge_left==1 && frame.edge_left==1 &&
              std::abs(old.d_left-frame.d_left-delta)<=.12) ||
              (old.edge_right==1 && frame.edge_right==1 &&
              std::abs(old.d_right-frame.d_right-delta)<=.12);
        const double shift = std::abs(same_edge ? std::remainder(delta,cfg.lane_width) : delta);
        // If the observed curve itself spans the axle there is no blind
        // lateral extension. A frame change still needs coherence above.
        return std::abs(wrap(a.heading-b.heading)) <= .20+turn &&
               (shift <= .12+travel || (!lane->center.empty() && lane->center.front().x <= 0));
      };
      if (!compatible(scene.frame)) {
        // Only the extrapolated part is uncertain. Connect fresh, confirmed
        // forward geometry to the previous axle projection in the same pose.
        if (!lane->center.empty() && lane->center.front().x > 0) {
          const Vec2 anchor{a.lateral*std::sin(a.heading),-a.lateral*std::cos(a.heading)};
          LaneFrame joined = *lane;
          joined.approach = smooth_path(lane->center).front()-lane->pose.to_local(pose.to_world(anchor));
          // Keep the incoming direction independent of the next arm.
          const double angle = a.heading + pose.yaw - lane->pose.yaw;
          const double delta = wrap(std::atan2(joined.approach.y,joined.approach.x)-angle);
          const double h = angle + clip(delta,-turn,turn);
          joined.approach = {std::cos(h),std::sin(h)};
          auto candidate = build(&joined);
          if (candidate.ok && compatible(candidate.frame) &&
              (accept || (now-accepted_->stamp <= .40 && coherent(old,candidate.frame)))) {
            accepted_ = std::move(joined);
            scene = std::move(candidate);
          }
        }
        accept = false;
      } else if (now-accepted_->stamp <= .40 && coherent(old,scene.frame)) {
        accept = true;
      }
    }
    if (accept) accepted_ = *lane;
  }
  LocalScene latest;  // (R4.0i) 최신 프레임 도로 (확정 전)
  if (accepted_) {
    const bool mismatch = !scene.ok || lane->stamp != accepted_->stamp;
    if (scene.ok && mismatch) latest = scene;
    scene = build(&*accepted_);  // same stamp may have an adjusted approach
    scene.expired = !scene.ok || now-accepted_->stamp > .40;
    scene.held = !scene.expired && (mismatch || now-accepted_->stamp > .30);
    if (scene.expired) {
      scene.ok = false;
      scene.frame = {};
      scene.blocked = false;
      scene.block_s = kNaN;
    }
  }
  scene.stable = accepted_.has_value() && scene.ok && !scene.held;
  if (scene.expired && latest.ok) scene.unconfirmed = latest.frame;
  // (R4.1) 경계 증거 지도: 새 차선 프레임 반영 후 계획 시점 스냅샷과 이번 주기 격자 (확정·미확정 도로 공통)
  {
    BoundaryConfig bc;
    bc.max_age = cfg.road_max_age;
    if (lane) boundary_.update(*lane, bc);
    MaskConfig mc;
    mc.lane_width = cfg.lane_width;
    auto lines = boundary_.snapshot(pose, odo, now, bc);
    auto mask = DrivableMask::build(lines, cfg.fp, mc);
    // 도로 영역 판정 = 격자(경계 지도). 차로 구성(LaneSlots)은 안내·비용용이며 실패해도 판정 모델은 유지
    for (RoadFrame* fr : {&scene.frame, &scene.unconfirmed}) {
      fr->camera = true;
      fr->lines = lines;
      fr->mask = mask;
      double dl, dr;
      auto slots = lane_slots(fr->center, lines, fr->lane_width, &dl, &dr);
      if (slots.empty()) continue;
      fr->lanes = std::move(slots);
      fr->d_left = dl;
      fr->d_right = dr;
    }
  }
  if (scene.ok) locate(scene, current, cfg);
  scene.scan_fresh = valid;
  if (valid && previous_scan_ && previous_scan_->stamp < scan->stamp &&
      now-previous_scan_->stamp <= cfg.safety.max_scan_age) scene.previous_scan = previous_scan_;
  if (valid) for (const auto& m : memory_)
    if (m.stamp < scan->stamp && now-m.stamp <= .60) scene.occupied.push_back(pose.to_local(m.world));
  return scene;
}
}  // namespace tt02
