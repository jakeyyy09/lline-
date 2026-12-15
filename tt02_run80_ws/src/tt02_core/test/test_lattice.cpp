// Sensor-time, trajectory and actuator contracts. No ROS or motor calls.
#include <cstdio>
#include "tt02_core/missions.hpp"
using namespace tt02;

int main() {
  int failures = 0;
  auto check = [&](bool ok, const char* name) {
    std::printf("%s %s\n", name, ok ? "PASS" : "FAIL");
    failures += !ok;
  };
  DriveConfig cfg;
  LatticeSearch search;
  RoadFrame road;
  road.lanes = {0., .52, -.52};
  road.d_left = .78;
  road.d_right = -.78;
  for (int i = -10; i <= 20; ++i) road.center.push_back({i * .05, 0});
  check(cfg.safety.margin == .03 && search.cfg.margin == cfg.safety.margin, "shared_30mm_default");
  double first = kInf;
  check(!search.lane_blocked(road, {{2.3, 0}}, 0, 1.6, .20, &first) && !std::isfinite(first),
        "point_beyond_short_center_not_pulled_closer");
  check(search.lane_blocked(road, {{2.3, 0}}, 0, 2.5, .20, &first) && std::abs(first - 2.3) < 1e-6,
        "guidance_tangent_preserves_station");
  auto a = search.plan(road, {{1.55, 0}}, -.8, .45, {});
  auto b = search.plan(road, {{1.55, 0}}, .8, .45, {});
  check(a.ok && b.ok && a.path[1].y < 0 && b.path[1].y > 0, "actual_steering_changes_first_primitive");
  check(a.expanded <= 32 * 5 * 13 && a.checked >= 1 && a.checked <= 8, "beam_and_finalist_bound");
  auto slow = search.plan(road, {}, -.8, .10, {}, .18);
  check(slow.ok && slow.speed <= .18 && a.ok && slow.path[1].y > a.path[1].y, "speed_and_response_limit");
  auto straight = search.plan(road, {}, 0, .30, {});
  check(straight.ok && !search.verify(road, straight.path, {{1.90, 0}}, 0, .30, 2.6, nullptr, nullptr, nullptr, true),
        "actual_xy_outside_center_still_blocks");
  // An XY prior must not inherit a discontinuous (s,d) representation.
  const auto xy_a = search.plan(road, {}, 0, .30, {{.2, -.52}}, .30, nullptr, kNaN, &straight.path);
  const auto xy_b = search.plan(road, {}, 0, .30, {{.2, .52}}, .30, nullptr, kNaN, &straight.path);
  bool same_xy = xy_a.ok && xy_b.ok && xy_a.path.size() == xy_b.path.size();
  if (same_xy) for (size_t i = 0; i < xy_a.path.size(); ++i)
    same_xy = same_xy && norm(xy_a.path[i] - xy_b.path[i]) < 1e-8;
  check(same_xy, "xy_continuity_independent_of_previous_sd");
  // A distant road edge must still fail verification; the reported prefix
  // is diagnostic only until a truncated candidate passes a separate verify.
  RoadFrame bent = road;
  bent.center = {{-.5,0},{.8,0},{1.4,.5},{2.6,.5},{3.5,.5}};
  bent.d_left = .15; bent.d_right = -.15;
  Polyline probe;
  for (int i = -2; i <= 60; ++i) probe.push_back({i * .05, 0.});
  std::string edge_why;
  double edge_prefix = 0.;
  check(!search.verify(bent, probe, {}, 0., .30, 2.6, nullptr, &edge_why, nullptr, true, .30, &edge_prefix) &&
          edge_why == "road_edge" && edge_prefix > .15 && edge_prefix < 2.6,
        "distant_road_edge_rejected_with_prefix");
  Polyline wall;
  for (int i = -16; i <= 16; ++i) wall.push_back({1.6, .05 * i});
  check(!search.plan(road, wall, 0, .3, {}).ok, "wall_has_no_route");
  std::vector<Pose2> poses{{0, 0, 0}, {.7, 0, 0}};
  auto room = [&](double y) {
    return SafetySupervisor::free_distance(poses, {{.75, y}}, cfg.fp, cfg.safety.margin, nullptr);
  };
  check(room(.119) == 0 && room(.121) > .6, "safety_29mm_vs_31mm");
  SceneHistory history;
  ScanFrame scan;
  scan.pose_ok = true;
  scan.stamp = 1;
  scan.n_beams = scan.n_valid = 720;
  scan.pts = {{1.4, 0}};
  LaneFrame lane;
  lane.stamp = 1;
  lane.center = road.center;
  lane.pose_ok = true;
  auto unseen = history.update(&lane, &scan, {}, 0, .99, cfg);
  check(!unseen.scan_fresh && unseen.occupied.empty(), "future_scan_excluded");
  auto seen = history.update(&lane, &scan, {}, 0, 1, cfg);
  check(!seen.stable && seen.observed.size() == 1, "single_frame_not_stable");
  scan.stamp = lane.stamp = 1.1;
  scan.pts.clear();
  history.update(&lane, &scan, {.04, 0, 0}, .04, 1.1, cfg);
  lane.stamp = 1.15;
  auto masked = history.update(&lane, &scan, {.04, 0, 0}, .04, 1.15, cfg);
  check(masked.stable && masked.observed.empty() && masked.occupied.size() == 1 &&
            std::abs(masked.occupied[0].x - 1.36) < 1e-6,
        "occlusion_memory_compensated_without_camera_reconfirmation");
  auto stale = history.update(&lane, &scan, {}, 0, 1.5, cfg);
  check(!stale.scan_fresh && stale.occupied.empty(), "stale_scan_not_retimestamped");
  ArcModel arc{0, 0, 0, 1.25, -1, kPi / 2};
  check(path_poses(arc.sample(-.05, .50, .025), -.8, .3, 1.6, poses, &arc) >= 1.59 && poses.back().y < -.65,
        "arc_preview_beyond_reference_end");
  // Blocked, then lose the short base reference for one frame.
  MissionBoard board(cfg.mission);
  for (auto& pt : wall) pt.x = 1.8;
  lane.stamp = 1.;
  LocalScene narrow = LocalScene::build(&lane, {}, 0., 1., wall, cfg);
  narrow.scan_fresh = true;
  check(!narrow.blocked && std::abs(narrow.block_s - 1.8) < 1e-6, "preview_distance_between_diagnostic_and_corridor");
  TrajectoryPlanner planner(cfg);
  ObstacleMission obstacle(cfg, planner);
  PlanContext ctx;
  ctx.road = &narrow;
  ctx.pts = &wall;
  ctx.t = 1;
  ctx.speed = .3;
  board.obstacle_pts = wall;
  board.obstacle_blocking = true;
  board.base_len = path_poses(road.center, 0, .3, 1.6, board.base_poses);
  obstacle.observe(ctx, board);
  check(!obstacle.trigger(ctx, board), "blocked_preview_not_published");
  MissionPlan p;
  p.v_cap = .50;
  obstacle.advise_idle(ctx, board, p);
  check(p.v_cap == cfg.mission.v_block, "distant_preview_slows_before_hold");
  board.base_poses.clear();
  ctx.t += .05;
  p.v_cap = .50;
  obstacle.advise_idle(ctx, board, p);
  check(p.v_cap <= cfg.mission.v_block, "missing_reference_cannot_release_pending_hazard");
  Polyline axis{{0,0},{0,0},{1,0},{1,0}};
  check(project(axis,{1.6,0}).station == 1 && project_road(axis,{1.6,0}).station == 1.6 &&
        project_road(axis,{-.3,0}).station == -.3, "finite_vs_tangent_with_duplicate_endpoints");
  LaneFrame jump = lane;
  for (auto& q : jump.center) q.y += .35;
  jump.stamp = 1.20;
  auto held = history.update(&jump,nullptr,{.10,.05,0},.10,1.20,cfg);
  check(held.held && !held.stable && std::abs(project_road(held.frame.center,{}).lateral-.05)<1e-6,
        "reject_lateral_jump_reproject_last_good");
  jump.stamp = 1.25;
  history.update(&jump,nullptr,{},0,1.25,cfg);
  auto repeated = history.update(&jump,nullptr,{},0,1.26,cfg);
  check(repeated.held, "same_observation_cannot_confirm_switch");
  jump.stamp = 1.30;
  auto changed = history.update(&jump,nullptr,{},0,1.30,cfg);
  check(changed.stable && !changed.held, "accept_three_consistent_new_frames");
  auto expired = history.update(&jump,nullptr,{},0,1.71,cfg);
  check(expired.expired && !expired.ok && expired.frame.center.empty(), "bounded_road_hold");

  SceneHistory memory;
  ScanFrame lidar;
  lidar.pose_ok = true;
  lidar.stamp = 2.;
  LidarConfig lc;
  std::vector<float> rays(720,4.f);
  rays[0] = 1.;
  auto sense = [&]() {
    convert_scan(lc,cfg.fp,rays.data(),720,-kPi,kPi/360,lidar);
    return memory.update(nullptr,&lidar,{},0,lidar.stamp,cfg);
  };
  sense();
  rays[0] = 0;
  for (int i=1; i<=4; ++i) { lidar.stamp = 2+i*.1; sense(); }
  check(sense().occupied.size()==1,"remember_behind_dropout_four_scans");
  rays[0] = 4;
  lidar.stamp = 2.5;
  check(sense().occupied.empty(),"clear_only_after_positive_free_observation");
  rays[0] = 1;
  lidar.stamp = 2.6;
  sense();
  rays[0] = 0;
  lidar.stamp = 3.3;
  auto free_scene = sense();
  check(free_scene.occupied.empty(),"bounded_obstacle_memory");
  ActivePath forward;
  forward.world = road.center;
  ctx.scan = &lidar;
  ctx.road = &free_scene;
  ctx.speed = .3;
  auto limit = [&]() {
    MissionPlan request;
    request.v_cap = .5;
    planner.limit_execution(ctx, forward, request);
    return request;
  };
  check(limit().v_cap == .5, "isolated_dropout_does_not_slow_clear_lane");
  for (int i=0;i<720;++i) if (i<=14 || i>=706) lidar.rays[i]=0;
  auto slow_view = limit();
  check(slow_view.v_cap > 0 && slow_view.v_cap < .5, "partial_visibility_limited_not_blocked");
  for (int i=0;i<720;++i) if (i<=30 || i>=690) lidar.rays[i]=0;
  auto blind = limit();
  check(blind.hold_brake && blind.v_cap==0,"unobserved_inside_stopping_distance");
  lidar.rays.assign(720,4);
  lidar.angle_step = .0087;
  lidar.first_angle = .01749;
  check(limit().v_cap==.5, "rounded_full_scan_seam_is_not_blind");
  lidar.first_angle = 0;
  lidar.rays[0]=.25;
  check(limit().hold_brake,"cannot_interpolate_across_occluder");
  std::printf("fails=%d\n", failures);
  return failures != 0;
}
