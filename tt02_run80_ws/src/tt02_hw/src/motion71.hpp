#pragma once
#include "tt02_core/vehicle_model.hpp"  // Run80: tt02_core 로 이동 (내용 동일)
#include <algorithm>
#include <array>
#include <cmath>
namespace motion71 {
struct State {
 double x=0,y=0,h=0,odo=0,stamp=0,k=0; bool initialized=false,valid=true;
 bool update(double distance,double time,double previous_k,bool healthy){
  if(!healthy||!std::isfinite(distance)||!std::isfinite(time)||!std::isfinite(previous_k)){valid=false;return false;}
  if(!valid)return false;
  if(initialized){double ds=distance-odo;if(time<=stamp||ds<0||ds>=.20){valid=false;return false;}
   double dh=ds*previous_k;x+=ds*std::cos(h+dh/2);y+=ds*std::sin(h+dh/2);h+=dh;
  }
  initialized=true;odo=distance;stamp=time;k=previous_k;return true;
 }
};
inline double curvature(int us,int center,int right,int left){
 return tt02_model::interp(us,tt02_model::pwm_table(center,right,left),tt02_model::curvature);
}
}
