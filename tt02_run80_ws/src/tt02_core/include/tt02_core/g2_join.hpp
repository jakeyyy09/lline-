// 공통 경로 연결기 (Run76 continuous76.cpp r76_bridge + Run78A continuous76.candidates/corridor65.overlap 이식).
// 기존 확정 경로 위의 점에서 새 경로 위의 점까지 5차 Hermite 곡선으로 연결해 위치·방향·곡률(G2)을 연속으로 만든다.
// 연결 경로는 후보일 뿐이며, 승인은 TrajectoryPlanner 가 담당 미션의 검증(verify)을 통과한 경우에만 한다.
// 제어 법칙·충돌 검증기는 바꾸지 않는다. 좌표는 모두 현재 차량좌표.
#pragma once
#include <vector>
#include "tt02_core/common.hpp"

namespace tt02 {
// 3점 가중 접선(비등간격 보정) + 곡률 2*cross(u,v)/(a*b*c)  (r76 jet)
bool path_jet(const Polyline& p, int i, Vec2& tangent, double& k);
// a[i] -> b[j] 5차 Hermite 연결 (양 끝 G2). 조밀 4배 샘플로 곡률 한계·곡률 변화율(|dk/ds|*max(.1,v) <= rate) 검사.
// 성공 시 mid = 연결 구간 점 (mid.front()==a[i], mid.back()==b[j]).
// max_len: 연결 직선거리 상한 (기본 .95 = 기존. R3.1d 분기 경로 횡이동 연결만 더 길게 사용)
bool hermite_bridge(const Polyline& a, int i, const Polyline& b, int j, double speed, double rate, double scale, Polyline& mid, double max_len = .95);

struct Overlap { std::vector<double> x, ya, yb; };   // 공통 x 구간 0.025 m 간격 보간 (x 단조 경로만)
bool path_overlap(const Polyline& a, const Polyline& b, Overlap& o, double x_lo = -1e9, double x_hi = 1e9);

// 경로가 관측 경계(좌 +, 우 -) 안쪽 margin 이상인지 (경계와 겹치는 x 구간만 검사, 경계 없으면 통과) (corridor65.inside_observed)
bool inside_edges(const Polyline& path, const Polyline* left, const Polyline* right, double margin = .035);

// 연결 후보: a[:i] + mid + b[j+1:]. 원 경로 편차 <= .12 m, x 역행 <= .025 m, 관측 경계 안(.035 m), 전체 곡률 한계·변화율 검사.
// score = dev + .06*mean(새 경로와의 거리) + .015*max|k| 오름차순 최대 limit 개. left/right: 관측 차로 경계 (없으면 nullptr)
std::vector<Polyline> g2_candidates(const Polyline& a, const Polyline& b, double speed, double rate,
                                    const Polyline* left, const Polyline* right, int limit = 3);
}  // namespace tt02
