#include "app/geometry.h"

namespace VisionGeometry {
bool estimate(const CameraLink::Target& target,float& xRedMm,float& yRedMm) {
  if(target.camera!=1 || target.x10>6400 || target.y10>4800) return false;
  const float u=target.x10*0.1f;
  const float v=target.y10*0.1f;
  xRedMm=-0.576548193f*u-0.021308849f*v+197.497275947f;
  yRedMm=-0.015875806f*u-0.600445967f*v+192.368136550f;
  return true;
}

bool clampToTravel(float& x,float& y,float xMax,float yMax) {
  bool inside=true;
  if(x<0) {x=0;inside=false;} else if(x>xMax) {x=xMax;inside=false;}
  if(y<0) {y=0;inside=false;} else if(y>yMax) {y=yMax;inside=false;}
  return inside;
}
}
