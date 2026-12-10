#pragma once
#include <algorithm>
#include <array>
#include <cmath>
namespace tt02_model {
inline constexpr std::array<double,7> curvature{-.998,-.939,-.505,0.,.475,.930,1.009};
inline std::array<double,7> pwm_table(int center=1730,int right=1480,int left=1980){
 std::array<double,7> t{}; const int b[]={1525,1540,1650,1762,1875,1990,2010};
 for(int i=0;i<7;++i) t[i]=b[i]>=1762?center+double(b[i]-1762)*(left-center)/248.:center-double(1762-b[i])*(center-right)/237.;
 return t;
}
inline double interp(double x,const std::array<double,7>& a,const std::array<double,7>& b){
 if(x<=a.front())return b.front();
 if(x>=a.back())return b.back();
 auto i=std::upper_bound(a.begin(),a.end(),x)-a.begin()-1;
 return b[i]+(x-a[i])*((b[i+1]-b[i])/(a[i+1]-a[i]));
}
}
