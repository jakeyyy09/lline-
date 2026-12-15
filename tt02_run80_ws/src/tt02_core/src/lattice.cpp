#include "tt02_core/lattice.hpp"
#include "tt02_core/safety.hpp"

namespace tt02 {
namespace {
struct Segment {
  Vec2 a, tangent;
  double length, heading;
};
struct Axis {
  std::vector<Segment> segments;
  explicit Axis(const Polyline& p) {
    for (size_t i = 1; i < p.size(); ++i) {
      Vec2 t = p[i] - p[i - 1];
      double len = norm(t);
      if (len > 1e-6) segments.push_back({p[i - 1], t * (1 / len), len, std::atan2(t.y, t.x)});
    }
  }
  const Segment& nearest(Vec2 p) const {
    double best = kInf;
    const Segment* chosen = &segments.front();
    for (auto& a : segments) {
      Vec2 d = p - a.a;
      Vec2 e = d - a.tangent * clip(dot(d, a.tangent), 0., a.length);
      double dd = dot(e, e);
      if (dd < best) {
        best = dd;
        chosen = &a;
      }
    }
    return *chosen;
  }
};
// Extend the tangent for guidance only. Never move a scan point onto a road sample.
Polyline extended(const Polyline& center, double horizon) {
  Polyline p = center;
  if (p.size() < 2) return p;
  Vec2 t = p.back() - p[p.size() - 2];
  if (norm(t) > 1e-6) p.push_back(p.back() + t * (horizon / norm(t)));
  return p;
}

// The search may score a continuation beyond the last measurement. Only
// the supported prefix can be executed. The same footprint test is used
// for primitives, closed-loop validation and the braking horizon.
struct Region {
  const RoadFrame& road;
  Axis corridor;
  explicit Region(const RoadFrame& r) : road(r), corridor(r.camera ? Polyline{} : extended(r.center, 6.)) {}
  // (R4.1) 카메라 도로 = 경계 지도 격자: 경계 근처 정밀 XY 차체 검사 + 연결 영역·미관측(Unknown) 판정.
  //   격자가 없으면 근거 없음 = Unknown. 미션 통로(콘)는 기존 중심선 ± d 검사.
  Coverage check(const Pose2& p, const Footprint& fp, double inset) const {
    if (road.camera) return road.mask ? road.mask->check(p, fp, inset) : Coverage::Unknown;
    if (corridor.segments.empty()) return Coverage::Inside;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    for (double x : {-fp.rear, fp.front})
      for (double y : {-fp.half, fp.half}) {
        const Vec2 q{p.x + c * x - s * y, p.y + s * x + c * y};
        const auto& a = corridor.nearest(q);
        const double d = cross(a.tangent, q - a.a);
        if (d > road.d_left || d < road.d_right) return Coverage::Outside;
      }
    return Coverage::Inside;
  }
};
}  // namespace

Coverage LatticeSearch::coverage(const RoadFrame& road, const Pose2& p, double inset) const {
  return Region(road).check(p, fp, inset);
}

double LatticeSearch::supported(const RoadFrame& road, const std::vector<Pose2>& poses) const {
  Region region(road);
  double room = 0;
  for (size_t i = 0; i < poses.size(); ++i) {
    if (region.check(poses[i], fp, line_in()) != Coverage::Inside) break;
    if (i) room += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return room;
}
bool LatticeSearch::lane_blocked(const RoadFrame& road, const Polyline& pts, double lane_d, double s_ahead,
                                 double half_w, double* s_first) {
  if (road.center.size() < 2) return false;

  Projection v = road.coordinate({});
  double sf = kInf;
  for (auto& p : pts) {
    Projection q = road.coordinate(p);
    double s = q.station - v.station;
    if (s > .05 && s < s_ahead && std::abs(q.lateral - lane_d) <= half_w) sf = std::min(sf, s);
  }
  if (s_first) *s_first = sf;
  return std::isfinite(sf);
}

double LatticeSearch::cons_free(const std::vector<Pose2>& poses, const Polyline& obs, const Polyline* lines,
                                const Footprint& fp, double margin, double line_in) {
  double f = SafetySupervisor::free_distance(poses, obs, fp, margin, nullptr);
  if (lines && !lines->empty()) {
    Footprint fl = fp;
    fl.half = std::max(.01, fp.half - line_in);
    fl.front = std::max(.01, fp.front - line_in);
    fl.rear = std::max(.0, fp.rear - line_in);
    f = std::min(f, SafetySupervisor::free_distance(poses, *lines, fl, 0., nullptr));
  }
  return f;
}
// Measured yellow paint against the predicted body (exact XY, same overlap
// allowance as island lines). A camera road checks it inside its mask; a
// mission corridor (cones) borrows the camera boundary map for paint only.
static bool hits_paint(const RoadFrame& road, const Pose2& p, const Footprint& fp, double inset) {
  return road.mask && road.mask->paint(p, fp, inset);
}

double LatticeSearch::edge_free(const RoadFrame& road, const std::vector<Pose2>& poses, bool paint_contact) const {
  if (!road.mask) return kInf;
  double dist = 0;
  for (size_t k=0; k<poses.size(); ++k) {
    const auto& p = poses[k];
    const bool hit = paint_contact ? hits_paint(road, p, fp, line_in()) :
                                     road.mask->axle_outside(p);
    if (hit) return dist;
    if (k) dist += std::hypot(p.x-poses[k-1].x,p.y-poses[k-1].y);
  }
  return kInf;
}
bool LatticeSearch::verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed,
                           double dist, double* min_clear, std::string* why, const Polyline* lines, bool lattice,
                           double target, double* confirmed_prefix) const {
  if (confirmed_prefix) *confirmed_prefix = 0.;
  Reference ref;
  ref.lattice = lattice;
  if (!ref.build(path)) {
    if (why) *why = "ref";
    return false;
  }
  std::vector<Pose2> poses;
  const double remaining = ref.end() - project(path, {0, 0}).station - .12;
  const double check = std::min(dist, remaining);
  if (check < .15 ||
      !rollout(ref, nullptr, Pose2{}, k0, std::max(.05, speed), check, sm, poses, 1. / kSteerRate, target)) {
    if (why) *why = "track_fail";
    return false;
  }
  double clear = kInf;
  double sfree = SafetySupervisor::free_distance(poses, pts, fp, cfg.margin, &clear);
  double L = 0;
  for (size_t i = 1; i < poses.size(); ++i) L += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  if (min_clear) *min_clear = clear;
  if (sfree < L - 1e-6) {
    if (why) *why = "collision";
    return false;
  }
  if (lines && !lines->empty() && cons_free(poses, {}, lines, fp, 0., line_in()) < L - 1e-6) {
    if (why) *why = "line";
    return false;
  }
  if (!road.camera && std::isfinite(edge_free(road,poses))) {  // 카메라 도로는 아래 영역 판정에 포함
    if (why) *why = "paint";
    return false;
  }
  Region region(road);
  double confirmed = 0;
  bool prefix = true;
  for (size_t i = 0; i < poses.size(); ++i) {
    const auto& p = poses[i];
    auto status = region.check(p, fp, line_in());
    if (status == Coverage::Unknown) prefix = false;
    if (status == Coverage::Outside) {
      if (confirmed_prefix) *confirmed_prefix = confirmed;
      if (why) *why = "road_edge";  // (R4.0i) 카메라 영역·미션 통로 같은 경계 정책 (유지 경로는 연속 차선 프레임 확인)
      return false;
    }
    if (i && prefix) confirmed += std::hypot(p.x - poses[i - 1].x, p.y - poses[i - 1].y);
  }
  // Do not publish a tracker-only preview. The speed-dependent stopping
  // test uses the same region again on the actual command every plan tick.
  if (confirmed_prefix) *confirmed_prefix = confirmed;
  if (road.camera && confirmed < .15) {
    if (why) *why = "unknown";
    return false;
  }
  return true;
}

namespace {
constexpr int samples = 5;
struct State {
  Pose2 pose;
  double k = 0, v = 0, target = 0, cost = 0, rank = 0, d = 0, h = 0;
  int parent = 0, lane = 0;
  std::array<Vec2, samples> points;
};
double sq(double x) { return x * x; }
// Euclidean distance to a rotated body in sensor XY, independent of road length.
double clearance(const Pose2& p, const Polyline& nearby, const Footprint& fp) {
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  double d2 = kInf;
  for (Vec2 q : nearby) {
    double x = q.x - p.x, y = q.y - p.y;
    double u = c * x + s * y, v = c * y - s * x;
    d2 = std::min(d2, sq(std::max({0., u - fp.front, -fp.rear - u})) + sq(std::max(0., std::abs(v) - fp.half)));
  }
  return std::sqrt(d2);
}
bool advance(State& a, double cmd, double ds, const SteerModel& sm, const Footprint& fp, const Polyline& nearby,
             const AvoidConfig& cfg, double& gap) {
  gap = kInf;
  for (auto& point : a.points) {
    double left = ds / samples;
    while (left > 1e-7) {
      double dt = std::min(1. / kSteerRate, left / a.v);
      a.v += clip(a.target - a.v, -.6 * dt, .4 * dt);
      dt = std::min(dt, left / a.v);
      a.k = sm.response(a.k, cmd, dt);
      kinematic_step(a.pose, a.k, a.v, dt);
      left -= a.v * dt;
    }
    point = {a.pose.x, a.pose.y};
    gap = std::min(gap, clearance(a.pose, nearby, fp));
    if (gap < cfg.margin) return false;
  }
  return true;
}
// Retain different lateral corridors before filling remaining cells with
// alternative headings, applied curvatures and speed profiles.
void thin(std::vector<State>& pool, std::vector<State>& beam, int width, bool free_xy) {
  std::stable_sort(pool.begin(), pool.end(), [](const State& a, const State& b) { return a.rank < b.rank; });
  for (int pass = 0; pass < 2; ++pass)
    for (auto& a : pool) {
      if (int(beam.size()) >= width) return;
      bool seen = false;
      for (auto& b : beam) {
        const bool same_position = free_xy
          ? std::lround(a.pose.x/.055)==std::lround(b.pose.x/.055) &&
            std::lround(a.pose.y/.055)==std::lround(b.pose.y/.055)
          : std::lround(a.d/.055)==std::lround(b.d/.055);
        if (!same_position) continue;
        const double dh = free_xy ? wrap(a.pose.yaw-b.pose.yaw) : a.h-b.h;
        if (!pass || (std::abs(dh) < .10 && std::abs(a.k - b.k) < .4 && a.target == b.target)) {
          seen = true;
          break;
        }
      }
      if (!seen) beam.push_back(a);
    }
}
}  // namespace

// Preserve the regression-tested nominal planner exactly. Only a failed
// no_corridor can invoke a second search, not replace a valid path.
AvoidPlan LatticeSearch::plan(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                              const std::vector<Vec2>& prev, double limit, const Polyline* lines, double previous_cmd,
                              const Polyline* prev_xy) const {
  auto primary=plan_impl(road,pts,k0,speed,prev,limit,lines,previous_cmd,prev_xy,nullptr);
  if (primary.ok || primary.reason!="no_corridor" || !road.camera ||
      road.goal_hard || std::isfinite(road.goal) || (lines && !lines->empty()) ||
      !road.mask || road.center.size()<2) return primary;
  const auto layout=track_layout(road.lines,road.lane_width);
  // Require repeated cross sections containing a measured D/D pair (two
  // dividers) AND a measured adjacent lane. A single ambiguous dash,
  // island, or inferred lane must not trigger an alternative plan.
  int supported_rows=0;
  for (const auto& row:layout.sections) {
    if (row.s < .35 || row.s > cfg.horizon) continue;
    bool middle=false, outer=false;
    for (const auto& lane:row.lanes) {
      middle=middle || lane.role==LaneRole::Middle;
      outer=outer || lane.role==LaneRole::Left || lane.role==LaneRole::Right;
    }
    if (middle && outer) ++supported_rows;
  }
  const double direction=std::atan2(layout.forward.y,layout.forward.x);
  const double mismatch=std::abs(wrap(direction-road.coordinate({}).heading));
  // The new search addresses inconsistent guidance, not generic lack
  // of space. 0.25 rad (~14 deg) is a hypothesis to validate by replay.
  if (supported_rows<3 || mismatch<.25 || std::abs(direction)>.65) return primary;
  LatticeSearch retry=*this;
  retry.cfg.beam=std::max(cfg.beam,64);
  auto alternate=retry.plan_impl(road,pts,k0,speed,prev,limit,lines,previous_cmd,prev_xy,&layout);
  if (alternate.ok && alternate.reason=="lattice") {
    alternate.reason="xy_recovery";
    alternate.detail="nominal:"+primary.detail;
    return alternate;
  }
  primary.detail+=" retry_xy="+alternate.reason+" "+alternate.detail;
  return primary;
}

AvoidPlan LatticeSearch::plan_free_xy(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                              const std::vector<Vec2>& prev, double limit, const Polyline* lines, double previous_cmd,
                              const Polyline* prev_xy) const {
  const auto layout=road.camera && !road.goal_hard && !std::isfinite(road.goal) &&
    (!lines || lines->empty()) ? track_layout(road.lines,road.lane_width) : TrackLayout{};
  return plan_impl(road,pts,k0,speed,prev,limit,lines,previous_cmd,prev_xy,
                   layout.usable() ? &layout : nullptr);
}

AvoidPlan LatticeSearch::plan_impl(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                              const std::vector<Vec2>& prev, double limit, const Polyline* lines, double previous_cmd,
                              const Polyline* prev_xy, const TrackLayout* xy_layout) const {
  AvoidPlan out;
  const bool goal = std::isfinite(road.goal);
  const TrackLayout empty_layout;
  const auto& layout=xy_layout ? *xy_layout : empty_layout;
  const bool free_xy=xy_layout && layout.usable();
  const double forward_heading = std::atan2(layout.forward.y,layout.forward.x);
  out.goal_state = goal ? 3 : 0;
  Region region(road);
  if (road.center.size()<2 || !std::isfinite(k0) || !std::isfinite(speed) || !(limit > 0) ||
      !(cfg.ds >= .1 && cfg.ds <= .3) || !(cfg.horizon >= 1 && cfg.horizon <= 5)) {
    out.reason = "invalid_scene";
    return out;
  }
  const auto start = road.coordinate({});
  const double initial = start.lateral;
  const double goal_tol = std::max(.03, road.lane_width / 2 - fp.half - cfg.edge_margin);
  int depth = int(std::ceil(cfg.horizon / cfg.ds));
  const double step = cfg.horizon / depth;
  std::vector<std::vector<State>> layers(depth + 1);
  State root;
  root.k = clip(k0, kKMin, kKMax);
  root.v = std::max(.05, speed);
  root.d = initial;
  root.h = wrap(free_xy ? -forward_heading : -start.heading);
  for (double v : {limit, std::min(.18, limit)}) {
    root.target = v;
    layers[0].push_back(root);
    if (limit <= .18) break;
  }
  // R4.1 obstacle fix: continuity is physical XY, not the current lane reference.
  // Sample the previously approved path at the same forward arc lengths.
  std::vector<Vec2> previous_xy(depth + 1);
  std::vector<bool> previous_valid(depth + 1, false);
  if (prev_xy && prev_xy->size() > 1) {
    const double s0 = project(*prev_xy, {}).station;
    double s = 0.;
    int n = 1;
    for (size_t j = 1; j < prev_xy->size() && n <= depth; ++j) {
      const Vec2 a = (*prev_xy)[j - 1], d = (*prev_xy)[j] - a;
      const double len = norm(d);
      if (len <= 1e-9) continue;
      while (n <= depth && s0 + n * step <= s + len) {
        previous_xy[n] = a + d * clip((s0 + n * step - s) / len, 0., 1.);
        previous_valid[n++] = true;
      }
      s += len;
    }
  }
  std::vector<State> pool;
  Polyline nearby;
  const double reach = step + std::hypot(std::max(fp.front, fp.rear), fp.half) + cfg.margin + cfg.soft;
  for (int i = 1; i <= depth; ++i) {
    pool.clear();
    bool boundary_limited=false, blocked=false;
    int collision_reject=0, edge_reject=0, paint_reject=0, heading_reject=0;
    const double station = i * step;
    double prior = kNaN;
    if (!prev_xy) for (auto q : prev)
      if (q.x >= station) {
        prior = q.y;
        break;
      }
    for (size_t j = 0; j < layers[i - 1].size(); ++j) {
      const auto& b = layers[i - 1][j];
      nearby.clear();
      for (auto q : pts)
        if (std::abs(q.x - b.pose.x) < reach && std::abs(q.y - b.pose.y) < reach) nearby.push_back(q);
      for (double cmd : {kKMin, -.50, 0., .50, kKMax}) {
        ++out.expanded;
        State a = b;
        a.parent = int(j);
        double gap;
        if (!advance(a, cmd, step, sm, fp, nearby, cfg, gap)) {
          blocked = true;
          ++collision_reject;
          continue;
        }
        const auto seg = road.coordinate(a.points.back());
        a.d = seg.lateral;
        a.h = wrap(a.pose.yaw - (free_xy ? forward_heading : seg.heading));
        if (!road.camera && std::abs(a.h) > 1.2) { ++heading_reject; continue; }
        // Keep nominal primitives strictly inside the road. The original
        // verification allowance is reserved for tracking error, not width
        // that can be spent on a nominal detour in a blocked single lane.
        if (region.check(a.pose, fp, 0) == Coverage::Outside) {
          boundary_limited = true;
          ++edge_reject;
          continue;
        }
        // Prune before beam thinning so invalid arms cannot crowd out a turn.
        if (!road.camera && hits_paint(road,a.pose,fp,line_in())) { ++paint_reject; continue; }
        double lane = std::abs(a.d);
        for (size_t n = 0; n < road.lanes.size(); ++n) {
          double e = std::abs(a.d - road.lanes[n]);
          if (n == 0 || e < lane) {
            lane = e;
            a.lane = int(n);
          }
        }
        const double goal_err = goal ? std::abs(a.d - road.goal) : 0.;
        if (!free_xy) {
          const double stay = goal ? goal_err : std::abs(a.d - initial);
          const double near = std::max(0., cfg.margin + cfg.soft - gap);
          a.cost += step * (cfg.w_lane * sq(lane) + cfg.w_stay * sq(stay) + cfg.w_soft * sq(near) + .08 * sq(cmd) +
                            .055 * sq(cmd - b.k) + .3 * sq(a.h) + .45 * (limit - a.target) +
                            (previous_valid[i] ? cfg.w_prev * sq(norm(a.points.back() - previous_xy[i])) :
                              (std::isfinite(prior) ? cfg.w_prev * sq(a.d - prior) : 0.)));
          a.rank = a.cost + .40 * sq(a.h + .25 * a.k) + .3 * sq(lane);
          if (i == depth)
            a.rank += cfg.w_end * sq(lane) + 6 * sq(a.h) + .15 * sq(a.k) + 30 * sq(std::max(0., goal_err - goal_tol));
        } else {
          const double stay = goal ? goal_err : std::abs(a.d - initial);
          const double near = std::max(0., cfg.margin + cfg.soft - gap);
          const double guidance = free_xy ? layout.lane_error(a.points.back()) : lane;
          const Vec2 delta{a.pose.x-b.pose.x,a.pose.y-b.pose.y};
          const double progress = std::max(0.,step-dot(delta,layout.forward));
          // In free XY mode lane centres are weak guide costs, never required
          // states. Progress, clearance, steering and physical path continuity
          // are independent of the extrapolated reference or global LaneSlots.
          const double guide_cost = free_xy
            ? .25*cfg.w_lane*sq(guidance) + 4.*sq(progress)
            : cfg.w_lane*sq(lane) + cfg.w_stay*sq(stay);
          const double continuity = previous_valid[i] ? cfg.w_prev*sq(norm(a.points.back()-previous_xy[i]))
            : (!free_xy && std::isfinite(prior) ? cfg.w_prev*sq(a.d-prior) : 0.);
          a.cost += step * (guide_cost + cfg.w_soft*sq(near) + .08*sq(cmd) +
                            .055*sq(cmd-b.k) + .3*sq(a.h) + .45*(limit-a.target) + continuity);
          a.rank = a.cost + .40*sq(a.h+.25*a.k) + .3*sq(guidance);
          if (i == depth)
            a.rank += cfg.w_end*sq(guidance) + 6*sq(a.h) + .15*sq(a.k) +
                      30*sq(std::max(0.,goal_err-goal_tol));
        }
        pool.push_back(a);
      }
    }
    thin(pool, layers[i], cfg.beam, free_xy);
    if (layers[i].empty()) {
      // A known obstruction is not permission to creep toward a dead end.
      // Replan a short prefix only when boundary support runs out.
      if (boundary_limited && !blocked && road.camera && !road.goal_hard && i > 2 &&
          region.check(layers[i - 1].front().pose, fp, line_in()) == Coverage::Unknown) {
        depth = i - 1;
        layers.resize(depth + 1);
        break;
      }
      out.reason = "no_corridor";
      out.detail = "layer=" + std::to_string(i) + "/" + std::to_string(depth) +
          " parent=" + std::to_string(layers[i-1].size()) +
          " collision=" + std::to_string(collision_reject) +
          " edge=" + std::to_string(edge_reject) +
          " paint=" + std::to_string(paint_reject) +
          " heading=" + std::to_string(heading_reject) +
          " pool=" + std::to_string(pool.size()) + " xy=" + std::to_string(int(free_xy));
      return out;
    }
  }
  auto reached = [&](const State& a) { return goal && std::abs(a.d - road.goal) <= goal_tol && std::abs(a.h) < .20; };
  const auto& ends = layers.back();
  std::stable_sort(layers.back().begin(), layers.back().end(),
                   [](const State& a, const State& b) { return a.rank < b.rank; });
  const bool possible = std::any_of(ends.begin(), ends.end(), reached);
  out.reason = "goal_unreachable";
  struct EdgeCandidate {
    Polyline path;
    std::vector<double> offsets;
    double cost, target, prefix;
  };
  std::vector<EdgeCandidate> edge_candidates;
  for (size_t n = 0; n < ends.size() && out.checked < cfg.finalists; ++n) {
    const auto& a = ends[n];
    if (out.ok && a.rank >= out.cost) break;  // sorted lower bound, nonnegative switch cost
    if (road.goal_hard && !reached(a)) continue;
    Polyline path(depth * samples + 1);
    int parent = int(n);
    std::vector<double> offsets(depth);
    for (int i = depth; i > 0; --i) {
      const auto& q = layers[i][parent];
      std::copy(q.points.begin(), q.points.end(), path.begin() + (i - 1) * samples + 1);
      offsets[i - 1] = q.d;
      parent = q.parent;
    }
    // Keep reference data past the last verified station for the tracker.
    Vec2 t{std::cos(a.pose.yaw), std::sin(a.pose.yaw)};
    for (int j = 0; j < 5; ++j) path.push_back(path.back() + t * .04);
    double cost = a.rank;
    if (std::isfinite(previous_cmd)) {
      Reference ref;
      ref.lattice = true;
      TrackCmd first;
      if (!ref.build(path) || !geometric_track(ref, std::max(.05, speed), {}, nullptr, first)) continue;
      cost += .08 * sq(first.k - previous_cmd);
      if (out.ok && cost >= out.cost) continue;
    }
    std::string why;
    double mc;
    ++out.checked;
    double prefix = 0.;
    if (!verify(road, path, pts, k0, speed, step*depth, &mc, &why, lines, true, a.target, &prefix)) {
      if (!out.ok) out.reason = "verify_" + why;
      // verify checks the complete collision rollout before the road edge.
      // Never shorten a collision failure or a hard mission goal.
      if (road.camera && !road.goal_hard && why == "road_edge" && prefix >= 1.0)
        edge_candidates.push_back({std::move(path), std::move(offsets), cost, a.target, prefix});
      continue;
    }
    out.ok = true;
    out.path = std::move(path);
    out.cost = cost;
    out.min_clear = mc;
    out.speed = a.target;
    out.lane = a.lane;
    out.reason = step*depth+1e-6<cfg.horizon ? "partial" : "lattice";
    out.goal_state = !goal ? 0 : reached(a) ? 1 : possible ? 2 : 3;
    out.d = std::move(offsets);
    out.s.clear();
    for (int i = 1; i <= depth; ++i) out.s.push_back(step * i);
  }
  // Only after all ordinary finalists fail: publish a shorter, independently
  // verified prefix of a candidate that already passed full collision checking.
  // Do not authorize the rejected tail. limit_execution still enforces the
  // newest observed prefix, stopping distance and LiDAR margin each tick.
  if (!out.ok && !edge_candidates.empty()) {
    std::stable_sort(edge_candidates.begin(), edge_candidates.end(),
                     [](const EdgeCandidate& a, const EdgeCandidate& b) { return a.cost < b.cost; });
    for (const auto& e : edge_candidates) {
      // Leave one lattice step before the first unsupported/violating pose.
      const int n = std::min(depth - 1, int(std::floor(e.prefix / step)) - 1);
      if (n < 2 || n * step < 1.0) continue;
      Polyline short_path(e.path.begin(), e.path.begin() + n * samples + 1);
      const Vec2 d = short_path.back() - short_path[short_path.size() - 2];
      const double len = norm(d);
      if (len <= 1e-9) continue;
      for (int j = 0; j < 5; ++j) short_path.push_back(short_path.back() + d * (.04 / len));
      double mc = kInf;
      std::string why;
      ++out.checked;
      if (!verify(road, short_path, pts, k0, speed, n * step, &mc, &why, lines, true, e.target))
        continue;
      out.ok = true;
      out.path = std::move(short_path);
      out.cost = e.cost;
      out.min_clear = mc;
      out.speed = e.target;
      out.goal_state = goal ? 3 : 0; // soft goal not yet confirmed
      out.reason = "partial_road_edge";
      out.d.assign(e.offsets.begin(), e.offsets.begin() + n);
      out.s.clear();
      for (int i = 1; i <= n; ++i) out.s.push_back(step * i);
      const double end_d = out.d.back();
      double best = kInf;
      for (size_t i = 0; i < road.lanes.size(); ++i) {
        const double err = std::abs(end_d - road.lanes[i]);
        if (err < best) { best = err; out.lane = int(i); }
      }
      break;
    }
  }
  return out;
}
}  // namespace tt02
