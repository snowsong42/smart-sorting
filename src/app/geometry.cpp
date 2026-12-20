#include "app/geometry.h"
#include "config.h"
#include <cmath>

namespace VisionGeometry {
bool estimate(const CameraLink::Target& target,float& xRedMm,float& yRedMm) {
  if(target.camera!=1 || target.x10>6400 || target.y10>4800) return false;
  const float du=target.x10*0.1f-C::cam1OriginU;
  const float dv=target.y10*0.1f-C::cam1OriginV;
  const auto& h=C::cam1Plane;
  const float d=1.0f+h[2][0]*du+h[2][1]*dv;
  if(!std::isfinite(d) || d<=1e-6f) return false;
  const float x=(h[0][0]*du+h[0][1]*dv)/d;
  const float y=(h[1][0]*du+h[1][1]*dv)/d;
  if(!std::isfinite(x) || !std::isfinite(y)) return false;
  xRedMm=x;
  yRedMm=y;
  return true;
}

bool clampToTravel(float& x,float& y,float xMax,float yMax) {
  bool inside=true;
  if(x<0) {x=0;inside=false;} else if(x>xMax) {x=xMax;inside=false;}
  if(y<0) {y=0;inside=false;} else if(y>yMax) {y=yMax;inside=false;}
  return inside;
}
}
