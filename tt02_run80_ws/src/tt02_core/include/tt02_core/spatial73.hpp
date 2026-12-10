#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
// Exact nearest distance to the union of predicted oriented footprints.
// The tree bounds are conservative: never discard a possible closer pose.
namespace spatial73 {
struct Box {double x0,y0,x1,y1;};
inline Box merge(Box a,Box b){return {std::min(a.x0,b.x0),std::min(a.y0,b.y0),std::max(a.x1,b.x1),std::max(a.y1,b.y1)};}
inline double lower(Box b,double x,double y){double a=std::max({0.,b.x0-x,x-b.x1}),c=std::max({0.,b.y0-y,y-b.y1});return a*a+c*c;}
struct Pose {double x,y,c,s;Box b;};
struct Node {Box b;int lo,hi,left=-1,right=-1;};
class SweepIndex {
 std::vector<Pose> p;std::vector<Node> nodes;double front,rear,half;
 int build(int lo,int hi){Box b=p[lo].b;for(int i=lo+1;i<hi;++i)b=merge(b,p[i].b);int id=int(nodes.size());nodes.push_back({b,lo,hi});if(hi-lo>6){int mid=(lo+hi)/2;bool x=b.x1-b.x0>=b.y1-b.y0;std::nth_element(p.begin()+lo,p.begin()+mid,p.begin()+hi,[x](const Pose&a,const Pose&b){return x?a.x<b.x:a.y<b.y;});int l=build(lo,mid),r=build(mid,hi);nodes[id].left=l;nodes[id].right=r;}return id;}
 void query(int i,double x,double y,double& best)const{const Node& n=nodes[i];if(lower(n.b,x,y)>best)return;if(n.left<0){for(int j=n.lo;j<n.hi;++j){const auto&a=p[j];double dx=x-a.x,dy=y-a.y,lx=a.c*dx+a.s*dy,ly=-a.s*dx+a.c*dy;double ex=std::max(0.,std::max(-rear-lx,lx-front)),ey=std::max(0.,std::abs(ly)-half);best=std::min(best,ex*ex+ey*ey);if(best==0)return;}return;}int a=n.left,b=n.right;if(lower(nodes[a].b,x,y)>lower(nodes[b].b,x,y))std::swap(a,b);query(a,x,y,best);if(best>0)query(b,x,y,best);}
public:
 SweepIndex(const double*q,int m,double f,double r,double w):front(f),rear(r),half(w){p.reserve(m);nodes.reserve(2*m);for(int j=0;j<m;++j){double x=q[3*j],y=q[3*j+1],c=std::cos(q[3*j+2]),s=std::sin(q[3*j+2]);double mid=(f-r)*.5,l=(f+r)*.5,xx=x+mid*c,yy=y+mid*s,ex=l*std::abs(c)+w*std::abs(s),ey=l*std::abs(s)+w*std::abs(c);double pad=1e-12*(1+std::abs(x)+std::abs(y)+f+r+w);p.push_back({x,y,c,s,{xx-ex-pad,yy-ey-pad,xx+ex+pad,yy+ey+pad}});}if(m>0)build(0,m);}
 double distance2(double x,double y)const{double best=std::numeric_limits<double>::infinity();if(!nodes.empty())query(0,x,y,best);return best;}
};
}
