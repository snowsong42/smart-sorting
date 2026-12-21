#include "app/vision.h"

namespace {
constexpr uint8_t kMinQuality=60;
bool ignoredValid=false;
uint16_t ignoredX10=0,ignoredY10=0;

bool selectTarget(uint8_t index,const CameraLink::Target* items,uint16_t valid,
                  uint8_t expected,uint8_t reason,uint8_t& chosenId,uint8_t& scene) {
  CameraLink::Target best{};
  for(uint8_t pass=0;pass<2;++pass) {
    for(uint8_t id=0;id<expected;++id) {
      if(!(valid&(uint16_t(1)<<id))) continue;
      const CameraLink::Target& t=items[id];
      if(index==0) {
        if(!t.group || t.quality<kMinQuality) continue;
        if(pass==0 && ignoredValid && Vision::nearPixel(t,ignoredX10,ignoredY10)) continue;
      } else if(expected!=1 || reason!=0 || t.shape<1 || t.shape>9 ||
                t.color<1 || t.color>6 || t.quality<70) continue;
      if(best.id==0 || t.quality>best.quality) best=t;
    }
    if(best.id!=0) break;
  }
  if(best.id==0) {
    scene=expected==0 && reason==1 ? 2 : 3;
    return false;
  }
  chosenId=best.id;
  scene=1;
  return true;
}
}

namespace Vision {
void begin() {
  ignoredValid=false;
  CameraLink::setSelector(selectTarget);
}

bool selected(Target& target,Channel channel) {return CameraLink::selected(target,channel);}
uint8_t sceneStatus(Channel channel) {return CameraLink::sceneStatus(channel);}
uint8_t eventCount() {return CameraLink::eventCount();}
uint8_t receivedCount() {return CameraLink::receivedCount();}
uint8_t finishedCount() {return CameraLink::finishedCount();}
bool at(uint8_t index,Target& target) {return CameraLink::at(index,target);}
bool linkUp(Channel channel) {return CameraLink::linkUp(channel);}
void requestFresh(Channel channel) {CameraLink::requestFresh(channel);}
uint16_t requestNumber(Channel channel) {return CameraLink::requestNumber(channel);}
bool complete(uint8_t result,Channel channel) {return CameraLink::complete(result,channel);}

bool nearPixel(const Target& target,uint16_t x10,uint16_t y10) {
  constexpr int32_t tolerance10=150;
  const int32_t dx=int32_t(target.x10)-x10,dy=int32_t(target.y10)-y10;
  return dx>=-tolerance10 && dx<=tolerance10 && dy>=-tolerance10 && dy<=tolerance10;
}
void ignoreTarget(uint16_t x10,uint16_t y10) {
  ignoredValid=true;ignoredX10=x10;ignoredY10=y10;
}
void clearIgnoredTarget() {ignoredValid=false;}
}
