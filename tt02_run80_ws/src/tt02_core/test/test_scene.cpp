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
  return failures != 0;
}
