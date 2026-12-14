// Regression contracts for finite boundaries and causal free-space support.
#include <cstdio>
#include "tt02_core/missions.hpp"
using namespace tt02;

int main() {
  int failures = 0;
  auto check = [&](bool ok, const char* name) {
    std::printf("%s %s\n",name,ok ? "PASS" : "FAIL");
    failures += !ok;
  };
  DriveConfig cfg;
  Polyline paint;
  for (int i=0; i<=20; ++i) paint.push_back({.45+i*.02,.26});
  for (int i=1; i<=60; ++i) paint.push_back({.85+i*.015,.26-i*.013});
  auto fixed = unfold_offset(paint,-.26);
  check(usable_path(fixed,.65,8) && fixed.back().y < -.6, "fold_preserves_far_arm");
  LaneFrame split;
  split.has_left = true;
  split.left_yellow = 1;
  split.left.assign(paint.begin(), paint.begin()+21);
  split.observed.push_back({'Y',Polyline(paint.begin()+21,paint.end())});
  LocalScene::repair_guide(split,.52);
  check(usable_path(split.center,.65,8) && split.left.size()==21 && split.approach.y==0,
        "split_guidance_keeps_original_paint_and_near_heading");
  LaneFrame long_arm = split;
  long_arm.center = {{.45,0},{1.,0}};
  long_arm.approach = {};
  LocalScene::repair_guide(long_arm,.52);
  check(long_arm.center.size()>8 && norm(long_arm.approach)==0,"retain_long_incoming_chord");
  LaneFrame short_arm = split;
  short_arm.center = {{.45,0},{.55,.02},{.65,.04},{.75,.06}};
  LocalScene::repair_guide(short_arm,.52);
  check(short_arm.center.size()>8 && short_arm.approach.x>0 &&
        std::abs(short_arm.approach.y/short_arm.approach.x-.2)<1e-5,
        "preserve_pre_repair_heading");
  split.center.clear();
  split.observed.push_back(split.observed.front());
  LocalScene::repair_guide(split,.52);
  check(split.center.empty(),"never_guess_fork_continuation");
  for (auto& p : paint) p.y = -p.y;
  check(usable_path(unfold_offset(paint,.26),.65,8), "mirrored_fold");
  paint.erase(paint.begin()+10,paint.begin()+15);
  check(unfold_offset(paint,.26).empty(),"no_bridge_across_missing_paint");

  LaneFrame f;
  f.pose_ok = true;
  f.stamp = 1;
  f.left_yellow = f.right_yellow = 1;
  f.has_left = f.has_right = true;
  f.left = {{.5,.26},{1.4,.26}};
  f.right = {{.5,-.26},{1.4,-.26}};
  SceneHistory continuity;
  LaneFrame axis;
  axis.pose_ok = true;
  for (int i=0;i<=30;++i) axis.center.push_back({.45+i*.05,0});
  auto feed = [&](LaneFrame frame, int n) {
    LocalScene result;
    for (int i=0;i<3;++i) {
      frame.stamp=1+.05*(n+i);
      result=continuity.update(&frame,nullptr,{},0,frame.stamp,cfg);
    }
    return result;
  };
  feed(axis,0);
  auto shifted = axis;
  for (auto& pt:shifted.center) pt.y+=.25;
  auto reject = feed(shifted,3);
  check(reject.held && std::abs(project_road(reject.frame.center,{}).lateral)<1e-6,
        "three_frames_cannot_move_stationary_axle");
  for (auto& pt:shifted.center) pt.y=cfg.lane_width;
  check(feed(shifted,6).held,"no_unobserved_lane_index_switch");
  auto rotated=axis;
  for (auto& pt:rotated.center) pt.y=.8*pt.x;
  check(!feed(rotated,9).stable,"three_frames_cannot_rotate_stationary_axle");
  auto bend=axis;
  for (auto& pt:bend.center) pt.y=.8*std::max(0.,pt.x-1.);
  auto accepted=feed(bend,12);
  check(accepted.stable && accepted.frame.center.back().y>.6,"allow_new_forward_bend");
  SceneHistory history;
  auto scene = history.update(&f,nullptr,{},0,1.,cfg);
  check(!scene.ok && scene.frame.edges.size()==2,"edges_survive_missing_guidance");
  f.has_right = false;
  f.stamp = 1.1;
  f.left.back().y = -.05;
  Pose2 car{.1,.04,.1};
  scene = history.update(&f,nullptr,car,.1,1.1,cfg);
  auto& edges = scene.frame.edges;
  check(edges.size()==2 && edges[1].remembered && !edges[0].remembered &&
        norm(edges[1].xy.front()-car.to_local({.5,-.26}))<1e-8 &&
        norm(edges[0].xy.back()-car.to_local({1.4,-.05}))<1e-8,"independent_pose_compensated_edges");
  f.stamp = 2.25;
  check(history.update(&f,nullptr,car,.1,2.25,cfg).frame.edges.size()==1,"no_permanent_ghost_boundary");
  f.left_yellow=0;
  check(SceneHistory{}.update(&f,nullptr,{},0,2.25,cfg).frame.edges.empty(),"dash_is_not_exterior");

  RoadFrame road;
  LatticeSearch search;
  for (int i=0;i<=20;++i) road.center.push_back({i*.1,0});
  road.edges.push_back({{{.7,.4},{.7,-.4}}});
  std::string why;
  check(!search.verify(road,road.center,{},0,.3,1.5,nullptr,&why,nullptr,true,.3) && why=="paint",
        "crossing_between_samples_rejects_reuse");
  road.edges.front().xy={{0,.07},{2,.07}};
  check(!std::isfinite(search.edge_free(road,{{}})),"existing_paint_overlap");
  road.edges.front().xy={{0,.05},{2,.05}};
  check(search.edge_free(road,{{}})==0,"paint_overlap_limit");

  ScanFrame now, prior;
  now.angle_step=kPi/360;
  now.first_angle=0;
  now.origin={.17,0};
  now.rays.assign(720,4);
  prior=now;
  prior.rays.assign(720,0);
  std::vector<Pose2> sweep{{},{.1,0,0}};
  auto room = [&](){return LocalScene::visible(now,{},sweep,cfg.fp,.03,&prior,true);};
  check(room()==0,"do_not_restart_on_single_clear_scan");
  prior=now;
  check(room()>.09,"two_clear_scans_release");
  now.rays[0]=.16;
  check(room()==0,"near_return_overrides_previous_free");
  now.rays.assign(720,0);
  check(room()==0,"no_unknown_as_free");
  TrajectoryPlanner planner(cfg);
  PlanContext ctx;
  LocalScene space;
  space.scan_fresh=true;
  ctx.road=&space;
  ctx.scan=&now;
  ActivePath path;
  path.world=road.center;
  auto limit = [&](double stamp) {
    now.stamp=stamp;
    MissionPlan plan;
    plan.v_cap=.30;
    planner.limit_execution(ctx,path,plan);
    return plan.v_cap;
  };
  check(limit(3.)==0,"blind_launch_blocked");
  now.rays.assign(720,4);
  check(limit(3.1)==0 && limit(3.1)==0,"repeated_plan_cannot_confirm_recovery");
  check(limit(3.21)>.29,"release_after_reaction_interval");
  // Guide corruption must not invent a wall or erase a physical one.
  RoadFrame xy;
  xy.center = {{0, 0}, {.4, 0}, {1, 1}};
  xy.area.camera = true;
  xy.lanes = {0};
  xy.area.left = {{{0, .26}, {1.35, .26}}, Evidence::Observed};
  xy.area.right.source = Evidence::Inferred;
  std::vector<Pose2> sweep2{{}, {.3, 0, 0}, {.6, 0, 0}, {.9, 0, 0}, {1.1, 0, 0}};
  check(std::abs(search.supported(xy, sweep2) - .9) < 1e-6, "finite_single_edge_prefix");
  check(search.supported(xy, {{}, {.4, -.18, 0}}) == 0, "missing_side_cannot_expand");
  check(search.supported(xy, {{}, {.4, .19, 0}}) > .39, "measured_paint_allows_overlap");
  check(search.verify(xy, road.center, {}, 0, .3, .9, nullptr, &why, nullptr, true, .3),
        "false_guide_cannot_block_measured_strip");
  xy.area.right = {{{0, -.26}, {.8, -.12}}, Evidence::Remembered};
  check(search.supported(xy, {{}, {.4, -.14, 0}}) == 0, "remembered_side_limits_body");
  xy.area = {};
  xy.area.camera = true;
  check(!search.plan(xy, {}, 0, .3, {}).ok, "unknown_road_never_approved");
  xy.area.left = {{{0, .26}, {.50, .26}}, Evidence::Observed};
  xy.area.right.source = Evidence::Inferred;
  path.lattice = true;
  space.frame = xy;
  ctx.speed = .50;
  check(limit(5.) == 0, "road_prefix_shorter_than_braking_distance");
  ctx.speed = 0;
  check(limit(5.3) > 0, "partial_prefix_allows_safe_restart");
  for (double jitter : {-.0005, 0., .0005}) {
    LaneFrame one;
    one.pose_ok = true;
    one.has_left = true;
    one.left_yellow = 1;
    for (int i = 0; i < 68; ++i)
      one.left.push_back({.45 + i * .02, .26 - .55 * std::max(0., i * .02 - .65) + (i % 2 ? jitter : -jitter)});
    SceneHistory single;
    LocalScene snapshot;
    for (int j = 1; j <= 3; ++j) {
      one.stamp = j * .05;
      snapshot = single.update(&one, nullptr, {}, 0, one.stamp, cfg);
    }
    auto solution = search.plan(snapshot.frame, {}, 0, .25, {});
    check(snapshot.ok && solution.ok && snapshot.frame.area.right.source == Evidence::Inferred,
          "submillimeter_single_edge_turn_without_center");
  }
  return failures != 0;
}
