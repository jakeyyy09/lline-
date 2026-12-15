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
  // (R4.1) 경계 증거 지도: 안내선과 독립, 자세 보상, 기억 만료, 흰 점선은 넘을 수 없는 경계가 아님
  auto yellow = [](const LocalScene& sc) { int n = 0; for (auto& l : sc.frame.lines) n += l.kind == 'Y'; return n; };
  auto has_point = [](const LocalScene& sc, Vec2 q) {
    for (auto& l : sc.frame.lines) for (auto p : l.xy) if (norm(p - q) < .005) return true;
    return false;
  };
  SceneHistory history;
  auto scene = history.update(&f,nullptr,{},0,1.,cfg);
  check(!scene.ok && yellow(scene)==2 && scene.frame.mask,"edges_survive_missing_guidance");
  f.has_right = false;
  f.stamp = 1.1;
  f.left.back().y = -.05;
  Pose2 car{.1,.04,.1};
  scene = history.update(&f,nullptr,car,.1,1.1,cfg);
  check(has_point(scene,car.to_local({.5,-.26})) && has_point(scene,car.to_local({1.4,-.05})),
        "independent_pose_compensated_edges");
  f.stamp = 2.25;
  check(yellow(history.update(&f,nullptr,car,.1,2.25,cfg))==1,"no_permanent_ghost_boundary");
  f.left_yellow=0;
  check(yellow(SceneHistory{}.update(&f,nullptr,{},0,2.25,cfg))==0,"dash_is_not_exterior");

  // 실측 노란선 정밀 검사 (미션 통로: 도색 제약만, 허용 겹침 line_in)
  auto with_lines = [&](RoadFrame& r, std::vector<std::pair<char, Polyline>> ls) {
    r.lines.clear();
    for (auto& [k, xy] : ls) {
      BoundaryLine b; b.kind = k; b.xy = xy; b.sigma.assign(xy.size(), .01);
      r.lines.push_back(b);
    }
    r.mask = DrivableMask::build(r.lines, cfg.fp, MaskConfig{});
  };
  RoadFrame road;
  LatticeSearch search;
  for (int i=0;i<=20;++i) road.center.push_back({i*.1,0});
  with_lines(road, {{'Y', {{.7,.4},{.7,-.4}}}});
  std::string why;
  check(!search.verify(road,road.center,{},0,.3,1.5,nullptr,&why,nullptr,true,.3) && why=="paint",
        "crossing_between_samples_rejects_reuse");
  with_lines(road, {{'Y', {{0,.07},{2,.07}}}});
  check(!std::isfinite(search.edge_free(road,{{}})),"existing_paint_overlap");
  with_lines(road, {{'Y', {{0,.05},{2,.05}}}});
  check(search.edge_free(road,{{}})==0,"paint_overlap_limit");
  road.mask.reset(); road.lines.clear();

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
  xy.camera = true;
  xy.lanes = {0};
  with_lines(xy, {{'Y', {{0, .26}, {1.35, .26}}}});
  std::vector<Pose2> sweep2{{}, {.3, 0, 0}, {.6, 0, 0}, {.9, 0, 0}, {1.1, 0, 0}};
  check(std::abs(search.supported(xy, sweep2) - .9) < 1e-6, "finite_single_edge_prefix");
  check(search.supported(xy, {{}, {.4, -.18, 0}}) == 0, "missing_side_cannot_expand");
  check(search.supported(xy, {{}, {.4, .19, 0}}) > .39, "measured_paint_allows_overlap");
  check(search.verify(xy, road.center, {}, 0, .3, .9, nullptr, &why, nullptr, true, .3),
        "false_guide_cannot_block_measured_strip");
  with_lines(xy, {{'Y', {{0, .26}, {1.35, .26}}}, {'Y', {{0, -.26}, {.8, -.12}}}});
  check(search.supported(xy, {{}, {.4, -.14, 0}}) == 0, "remembered_side_limits_body");
  with_lines(xy, {});
  check(!search.plan(xy, {}, 0, .3, {}).ok, "unknown_road_never_approved");
  {
    // (R4.1) 실차 074358 형상 근사 [가정 치수]: 비스듬한 노란선의 첫 적합점이 BEV 시작보다 앞(0.59 m).
    //   차체 앞 관측 행이 지원대와 끊기면 안 되고, 노란선 연장선 바깥은 지원하지 않음.
    Polyline y, d;
    for (int i = 0; i <= 50; ++i) y.push_back({.59 + i * .02, .34 + i * .009});
    for (int i = 0; i <= 50; ++i) d.push_back({.75 + i * .02, -i * .01});
    with_lines(xy, {{'Y', y}, {'D', d}});
    check(search.coverage(xy, {.15, 0, 0}, .03) == Coverage::Inside && xy.mask->cell({.50, .40}) != Coverage::Inside,
          "angled_near_end_connects_observed_rows_only");
  }
  // Reproduce the 120448 near-end gap: a crossable dash begins at .654 m.
  // Support reaches the first BEV row on both sides; a distant dash does not.
  with_lines(xy, {{'D', {{.654, -.074}, {1.40, -.074}}}});
  check(xy.mask->cell({.48, 0}) == Coverage::Inside &&
        search.coverage(xy, {.15, 0, 0}, search.line_in()) == Coverage::Inside,
        "dash_gap_654mm_connects_near_road");
  with_lines(xy, {{'D', {{1.10, -.074}, {1.75, -.074}}}});
  check(xy.mask->cell({.48, 0}) != Coverage::Inside,
        "distant_dash_does_not_fill_unseen_near_road");
  // Contact with paint cannot stop ordinary lane tracking; measured axle
  // departure and the original strict policy for avoidance remain active.
  for (int turn : {-1, 1}) {
    with_lines(xy, {{'Y', {{-.30, turn * .055}, {1.35, turn * .055}}}});
    const std::vector<Pose2> touch{{}, {.10, 0, 0}};
    check(search.edge_free(xy, touch) == 0 &&
          !std::isfinite(search.edge_free(xy, touch, false)),
          "ordinary_lane_paint_contact_allowed");
    check(std::isfinite(search.edge_free(xy, {{}, {.20, turn * .15, 0}}, false)),
          "ordinary_lane_axle_departure_still_blocks");
  }
  // Colour hysteresis is local to an already tracked divider: a new real
  // yellow without conflicting dash evidence is still accepted immediately.
  {
    BoundaryMap b;
    BoundaryConfig bc;
    LaneFrame f;
    f.pose_ok = true;
    Polyline p{{.50, .26}, {1.30, .26}};
    auto frame = [&](double t, char kind) {
      f.stamp = t;
      f.observed = {{kind, p}};
      b.update(f, bc);
      int n = 0;
      for (const auto& l : b.snapshot({}, 0., t, bc)) n += l.kind == 'Y';
      return n;
    };
    check(frame(1., 'D') == 0 && frame(1.05, 'Y') == 0 &&
          frame(1.10, 'D') == 0 && frame(1.15, 'Y') == 0 &&
          frame(1.20, 'Y') > 0, "one_frame_dash_colour_flip_not_a_wall");
    b.clear();
    check(frame(2., 'Y') > 0, "new_yellow_without_dash_is_immediate");
  }
  xy.mask.reset();
  check(search.coverage(xy, {}, 0) == Coverage::Unknown, "no_boundary_map_is_unknown");
  with_lines(xy, {{'Y', {{0, .26}, {.50, .26}}}});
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
    // 한쪽 경계만 있는 상태: 반대쪽 경계를 만들지 않음
    check(snapshot.ok && solution.ok && yellow(snapshot)==1,
          "submillimeter_single_edge_turn_without_center");
  }
  {
    // (R4.0i) 실차 083931 형상 근사 [가정 치수]: 왼쪽 노란선이 앞쪽 상자에 점점 가려지고(1.35 m -> .12 m -> 미관측),
    //   오른쪽은 흰 점선(너머 차로). 정차 상태로 도로 기억이 만료된 뒤에도 자차 차로와 오른쪽 차로가 영역 안이어야 함.
    auto line = [](double y, double x0, double x1) { Polyline l; for (double x=x0; x<=x1+1e-9; x+=.02) l.push_back({x,y}); return l; };
    Polyline box;   // 왼쪽 앞 상자 (x .67~.80, y .10~.40) + 오른쪽 앞 상자 (x 1.05~1.20, y -.55~-.85)
    for (double y=.10; y<=.40; y+=.01) box.push_back({.67,y});
    for (double y=-.55; y>=-.85; y-=.01) box.push_back({1.05,y});
    SceneHistory h;
    LocalScene sc;
    bool kept_far = true;
    for (int j=1; j<=50; ++j) {
      LaneFrame f;
      f.pose_ok = true; f.stamp = j*.05; f.seq = j;
      f.center = line(0,.45,1.8);
      f.has_right = true; f.right_yellow = 0; f.right = line(-.26,.45,1.8);
      f.observed.push_back({'D',f.right});
      if (j<=3) { f.has_left = true; f.left_yellow = 1; f.left = line(.26,.45,1.8); }
      else if (j<=6) { f.has_left = true; f.left_yellow = 1; f.left = line(.26,.45+.18*(j-3),1.8-.22*(j-3)); }
      if (f.has_left) f.observed.push_back({'Y',f.left});
      sc = h.update(&f, nullptr, {}, 0, f.stamp, cfg);
      if (j==6) {
        kept_far = false;
        for (auto& l : sc.frame.lines)
          if (l.kind == 'Y' && l.xy.back().x > 1.7 && l.xy.front().x < .5) kept_far = true;
      }
    }
    check(kept_far, "occluded_yellow_not_overwritten_by_short_view");
    auto p = search.plan(sc.frame, box, 0, 0, {}, .30);
    check(sc.ok && yellow(sc)==0 && sc.frame.lanes.size()==2 && p.ok,
          "occluded_yellow_dash_side_keeps_lanes_and_path");
    // 실제로 좁아진 도로 (흰 점선 없음, 한쪽 노란선만): 자차 차로 폭 밖 우회 금지
    LaneFrame one;
    one.pose_ok = true; one.has_left = true; one.left_yellow = 1; one.left = line(.26,.45,1.8); one.center = line(0,.45,1.8);
    SceneHistory h1;
    for (int j=1; j<=3; ++j) { one.stamp=j*.05; one.seq=j; sc = h1.update(&one, nullptr, {}, 0, one.stamp, cfg); }
    Polyline wall;   // 자차 차로 중앙 상자: 오른쪽으로 차로 폭을 넘어야만 통과
    for (double y=-.12; y<=.12; y+=.01) wall.push_back({.9,y});
    check(sc.ok && sc.frame.lanes.size()==1 && !search.plan(sc.frame, wall, 0, 0, {}, .30).ok,
          "narrow_road_single_edge_no_detour");
  }
  // R4.2: physical sections classify the user's track without a global
  // lane count. A single lane and the later three lanes coexist.
  {
    with_lines(xy, {{'Y',{{-.30,.26},{.50,.26},{1.05,.78},{3.10,.78}}},
                    {'D',{{1.05,.26},{3.10,.26}}},
                    {'D',{{1.05,-.26},{3.10,-.26}}},
                    {'Y',{{-.30,-.26},{.50,-.26},{1.05,-.78},{3.10,-.78}}}});
    const auto layout=track_layout(xy.lines,.52);
    bool single=false, three=false;
    for(const auto& row:layout.sections) {
      if(row.s>.10 && row.s<.40 && row.lanes.size()==1)
        single=single || row.lanes.front().role==LaneRole::Single;
      if(row.s>1.20 && row.s<1.80 && row.lanes.size()==3)
        three=three || (row.lanes[0].role==LaneRole::Right &&
                       row.lanes[1].role==LaneRole::Middle &&
                       row.lanes[2].role==LaneRole::Left);
    }
    check(single && three,"local_paint_pairs_single_to_three");
    // The ordinary road-mask safety policy remains unchanged. A measured
    // yellow edge must still reject an out-of-road body.
    check(search.coverage(xy,{1.30,.80,0.},0.)==Coverage::Outside,
          "track_layout_never_grants_boundary_permission");
    // A corrupted guide or slot representation must not change free XY
    // candidates when the physical paint, scan and vehicle state agree.
    with_lines(xy,{{'Y',{{-.30,.78},{3.10,.78}}},
                   {'D',{{-.30,.26},{3.10,.26}}},
                   {'D',{{-.30,-.26},{3.10,-.26}}},
                   {'Y',{{-.30,-.78},{3.10,-.78}}}});
    RoadFrame shifted=xy;
    xy.center={{-.40,0.},{3.10,0.}}; xy.lanes={0.,.52,-.52};
    shifted.center={{-.40,-.70},{.40,-.30},{3.10,.60}};
    shifted.lanes={-.78};
    const auto a=search.plan_free_xy(xy,{},0.,.30,{});
    const auto b=search.plan_free_xy(shifted,{},0.,.30,{});
    bool same=a.ok && b.ok && a.path.size()==b.path.size();
    if(same) for(size_t k=0;k<a.path.size();++k) same=same && norm(a.path[k]-b.path[k])<1e-8;
    check(same,"free_xy_independent_of_guide_and_slot");
    // The production planner must prefer a valid nominal plan and never
    // replace it with the experimental recovery merely because it exists.
    const auto nominal=search.plan(xy,{},0.,.30,{});
    check(nominal.ok && nominal.reason!="xy_recovery","nominal_path_precedes_xy_recovery");
    // A full-width LiDAR wall remains blocked even in the explicit XY search.
    Polyline blocked;
    for(int i=-16;i<=16;++i) blocked.push_back({1.20,.05*i});
    check(!search.plan_free_xy(xy,blocked,0.,.30,{}).ok,"xy_recovery_cannot_cross_wall");
  }
  return failures != 0;
}
