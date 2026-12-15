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
enum class Coverage { Inside, Outside, Unknown };
struct Region {
  const RoadFrame& road;
  Axis left, right, corridor;
  // (R4.0i) 사각지대(첫 경계점 앞) 차축 위치 경계 = 첫 경계점의 중심선 기준 횡위치를 차량 횡위치로 옮긴 값
  //   (차량이 차로 중앙이라는 가정 없음). 현재 차체가 놓인 폭은 실제 점유 근거로 항상 포함
  double axle_left = kNaN, axle_right = kNaN;  // 차량 y, 안쪽(+) 거리
  explicit Region(const RoadFrame& r)
      : road(r),
        left(r.area.left.xy),
        right(r.area.right.xy),
        corridor(r.area.camera ? Polyline{} : extended(r.center, 6.)) {
    if (r.center.size() >= 2) {
      const double self = project_road(r.center, {}).lateral;
      if (!r.area.left.xy.empty()) axle_left = project_road(r.center, r.area.left.xy.front()).lateral - self;
      if (!r.area.right.xy.empty()) axle_right = self - project_road(r.center, r.area.right.xy.front()).lateral;
    }
  }

  Coverage check(const Pose2& p, const Footprint& fp, double inset) const {
    const bool l = !left.segments.empty(), r = !right.segments.empty();
    if (!l && !r && road.area.camera) return Coverage::Unknown;
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    bool unknown = false;
    for (double x : {-fp.rear, fp.front})
      for (double y : {-fp.half, fp.half}) {
        Vec2 q{p.x + c * x - s * y, p.y + s * x + c * y};
        if (!road.area.camera) {  // explicit corridor supplied by a mission (e.g. cones)
          if (corridor.segments.empty()) continue;
          auto& a = corridor.nearest(q);
          double d = cross(a.tangent, q - a.a);
          if (d > road.d_left || d < road.d_right) return Coverage::Outside;
          continue;
        }
        auto outside = [&](const Axis& edge, int sign, bool single, Evidence evidence) {
          const auto& a = edge.nearest(q);
          Vec2 v = q - a.a;
          double along = dot(v, a.tangent);
          if (&a == &edge.segments.back() && along > a.length) {
            unknown = true;
            // A hypothetical tail may not escape between the ends of
            // parallel boundaries. Diverging edges do not specify a heading.
            if (l && r) {
              const auto u = left.segments.back().tangent;
              const auto w = right.segments.back().tangent;
              if (dot(u, w) > .98 && sign * cross(a.tangent, v) > 0) return true;
            }
            return false;
          }
          double gap = -sign * cross(a.tangent, v);
          // (R4.0i) 한쪽 경계만 있으면 허용 폭 = 같은 도로 모델의 주행 가능 범위 (흰 점선 차로 포함, estimate 와 동일 정의)
          double width = std::max(road.lane_width, road.d_left - road.d_right);
          const Segment& f = edge.segments.front();
          if ((&a == &f && along < 0) || (q.x < f.a.x && f.a.x > .05)) {
            // Camera near blind strip (vehicle x behind the first observed point):
            // interpolate between the axle boundary and the first supported point,
            // never measure to a diagonal section ahead or extrapolate a corner tangent.
            const double axle = sign > 0 ? axle_left : axle_right;
            const double w = clip(q.x / std::max(.01, f.a.x), 0., 1.);
            const double s0 = std::max(fp.half, std::isfinite(axle) ? axle : fp.half);
            gap = (1 - w) * s0 + w * sign * f.a.y - sign * q.y;
            width = std::max(width, (1 - w) * (s0 + fp.half) + w * width);  // 현재 차체 점유 폭에서 관측 폭으로 보간
          } else {
            double d = along - clip(along, 0., a.length);
            gap = std::copysign(std::sqrt(gap * gap + d * d), gap);
          }
          return gap < -(evidence == Evidence::Inferred ? 0. : inset) || (single && gap > width + 1e-9);
        };
        if ((l && outside(left, 1, !r, road.area.left.source)) || (r && outside(right, -1, !l, road.area.right.source)))
          return Coverage::Outside;
      }
    return unknown ? Coverage::Unknown : Coverage::Inside;
  }
};
}  // namespace

Projection RoadFrame::coordinate(Vec2 q) const {
  if (area.left.xy.empty() == area.right.xy.empty()) return project_road(center, q);
  const bool left = !area.left.xy.empty();
  auto a = project_road(left ? area.left.xy : area.right.xy, q);
  a.lateral += left ? d_left : d_right;  // (R4.0i) 경계 횡위치 = 주행 가능 범위 (Region 과 같은 정의)
  // A single outer edge can flare across lanes. It gives clearance,
  // not the direction for steering or terminal alignment.
  if (center.size() >= 2) a.heading = project_road(center, q).heading;
  return a;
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
// Clip each finite paint segment against the predicted body in body XY.
// Same paint overlap as island lines. This never changes obstacle margin.
static bool hits_paint(const RoadFrame& road, const Pose2& p, const Footprint& fp, double inset) {
  const double half = std::max(.01,fp.half-inset), front = std::max(.01,fp.front-inset);
  const double rear = std::max(0.,fp.rear-inset);
  const double c=std::cos(p.yaw), s=std::sin(p.yaw);
  for (const auto& edge : road.edges) {
    Vec2 a{};
    for (size_t i=0; i<edge.xy.size(); ++i) {
      const Vec2 q = edge.xy[i]-Vec2{p.x,p.y};
      const Vec2 b{c*q.x+s*q.y,c*q.y-s*q.x};
      if (i && std::min(a.x,b.x)<=front && std::max(a.x,b.x)>=-rear &&
          std::min(a.y,b.y)<=half && std::max(a.y,b.y)>=-half) {
        double lo=0, hi=1;
        auto clip_axis = [&](double x, double dx, double l, double h) {
          if (std::abs(dx)<1e-10) return x>=l && x<=h;
          double u=(l-x)/dx, v=(h-x)/dx;
          lo=std::max(lo,std::min(u,v));
          hi=std::min(hi,std::max(u,v));
          return lo<=hi;
        };
        if (clip_axis(a.x,b.x-a.x,-rear,front) && clip_axis(a.y,b.y-a.y,-half,half)) return true;
      }
      a=b;
    }
  }
  return false;
}

double LatticeSearch::edge_free(const RoadFrame& road, const std::vector<Pose2>& poses) const {
  if (road.edges.empty()) return kInf;
  double dist = 0;
  for (size_t k=0; k<poses.size(); ++k) {
    const auto& p = poses[k];
    if (hits_paint(road,p,fp,line_in())) return dist;
    if (k) dist += std::hypot(p.x-poses[k-1].x,p.y-poses[k-1].y);
  }
  return kInf;
}
bool LatticeSearch::verify(const RoadFrame& road, const Polyline& path, const Polyline& pts, double k0, double speed,
                           double dist, double* min_clear, std::string* why, const Polyline* lines, bool lattice,
                           double target) const {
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
  if (std::isfinite(edge_free(road,poses))) {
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
    if (i && prefix) confirmed += std::hypot(p.x - poses[i - 1].x, p.y - poses[i - 1].y);
    if (status == Coverage::Outside) {
      if (why) *why = "road_edge";  // (R4.0i) 카메라 영역·미션 통로 같은 경계 정책 (유지 경로는 연속 차선 프레임 확인)
      return false;
    }
  }
  // Do not publish a tracker-only preview. The speed-dependent stopping
  // test uses the same region again on the actual command every plan tick.
  if (road.area.camera && confirmed < .15) {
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
void thin(std::vector<State>& pool, std::vector<State>& beam, int width) {
  std::stable_sort(pool.begin(), pool.end(), [](const State& a, const State& b) { return a.rank < b.rank; });
  for (int pass = 0; pass < 2; ++pass)
    for (auto& a : pool) {
      if (int(beam.size()) >= width) return;
      bool seen = false;
      for (auto& b : beam) {
        if (std::lround(a.d / .055) != std::lround(b.d / .055)) continue;
        if (!pass || (std::abs(a.h - b.h) < .10 && std::abs(a.k - b.k) < .4 && a.target == b.target)) {
          seen = true;
          break;
        }
      }
      if (!seen) beam.push_back(a);
    }
}
}  // namespace

AvoidPlan LatticeSearch::plan(const RoadFrame& road, const Polyline& pts, double k0, double speed,
                              const std::vector<Vec2>& prev, double limit, const Polyline* lines, double previous_cmd) const {
  AvoidPlan out;
  const bool goal = std::isfinite(road.goal);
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
  root.h = wrap(-start.heading);
  for (double v : {limit, std::min(.18, limit)}) {
    root.target = v;
    layers[0].push_back(root);
    if (limit <= .18) break;
  }
  std::vector<State> pool;
  Polyline nearby;
  const double reach = step + std::hypot(std::max(fp.front, fp.rear), fp.half) + cfg.margin + cfg.soft;
  for (int i = 1; i <= depth; ++i) {
    pool.clear();
    bool boundary_limited=false, blocked=false;
    const double station = i * step;
    double prior = kNaN;
    for (auto q : prev)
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
          continue;
        }
        const auto seg = road.coordinate(a.points.back());
        a.d = seg.lateral;
        a.h = wrap(a.pose.yaw - seg.heading);
        if (!road.area.camera && std::abs(a.h) > 1.2) continue;
        // Nominal primitives must fit the road. Keep paint overlap for
        // tracking error in closed-loop validation, not extra lane width.
        if (region.check(a.pose, fp, 0) == Coverage::Outside) {
          boundary_limited = true;
          continue;
        }
        // Prune before beam thinning so invalid arms cannot crowd out a turn.
        if (!road.edges.empty() && hits_paint(road,a.pose,fp,line_in())) continue;
        double lane = std::abs(a.d);
        for (size_t n = 0; n < road.lanes.size(); ++n) {
          double e = std::abs(a.d - road.lanes[n]);
          if (n == 0 || e < lane) {
            lane = e;
            a.lane = int(n);
          }
        }
        const double goal_err = goal ? std::abs(a.d - road.goal) : 0.;
        const double stay = goal ? goal_err : std::abs(a.d - initial);
        const double near = std::max(0., cfg.margin + cfg.soft - gap);
        a.cost += step * (cfg.w_lane * sq(lane) + cfg.w_stay * sq(stay) + cfg.w_soft * sq(near) + .08 * sq(cmd) +
                          .055 * sq(cmd - b.k) + .3 * sq(a.h) + .45 * (limit - a.target) +
                          (std::isfinite(prior) ? cfg.w_prev * sq(a.d - prior) : 0.));
        a.rank = a.cost + .40 * sq(a.h + .25 * a.k) + .3 * sq(lane);
        if (i == depth)
          a.rank += cfg.w_end * sq(lane) + 6 * sq(a.h) + .15 * sq(a.k) + 30 * sq(std::max(0., goal_err - goal_tol));
        pool.push_back(a);
      }
    }
    thin(pool, layers[i], cfg.beam);
    if (layers[i].empty()) {
      // A known obstruction is not permission to creep toward a dead end.
      // Replan a short prefix only when boundary support runs out.
      if (boundary_limited && !blocked && road.area.camera && !road.goal_hard && i > 2 &&
          region.check(layers[i - 1].front().pose, fp, line_in()) == Coverage::Unknown) {
        depth = i - 1;
        layers.resize(depth + 1);
        break;
      }
      out.reason = "no_corridor";
      return out;
    }
  }
  auto reached = [&](const State& a) { return goal && std::abs(a.d - road.goal) <= goal_tol && std::abs(a.h) < .20; };
  const auto& ends = layers.back();
  std::stable_sort(layers.back().begin(), layers.back().end(),
                   [](const State& a, const State& b) { return a.rank < b.rank; });
  const bool possible = std::any_of(ends.begin(), ends.end(), reached);
  out.reason = "goal_unreachable";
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
    if (!verify(road, path, pts, k0, speed, step*depth, &mc, &why, lines, true, a.target)) {
      if (!out.ok) out.reason = "verify_" + why;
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
  return out;
}
}  // namespace tt02
