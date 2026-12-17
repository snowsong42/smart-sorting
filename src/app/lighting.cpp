#include "app/lighting.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "drivers/display.h"
#include "drivers/led.h"
#include "common/logger.h"

namespace Lighting {
namespace {
uint8_t idle=C::stripIdleLevel;
bool suspended=true;
uint32_t stripRestoreAtMs=0;

void white(uint8_t level) {
  Led::fill(level,level,level);
  Led::show();
}
}

void begin() {
  if(!Led::begin()) {notice("ERR strip allocation");return;}
  white(0);
}
void setBrightness(uint8_t value) {
  idle=value;
  suspended=false;
  white(idle);
}
void setSuspended(bool value) {
  if(Runtime::active() || suspended==value) return;
  suspended=value;
  white(value?0:idle);
}
void trayLight() {white(C::stripTrayLevel);}
void setCam2Light(bool on) {white(on?C::stripCam2Level:0);}
void endVisionLighting() {white(0);}
void setMeter(uint16_t value,uint16_t full,uint8_t pixels,bool duringClose) {
  if(Runtime::active() && !duringClose) return;
  uint8_t level=full?uint32_t(min(value,full))*C::stripMeterScale/full:0;
  Led::clear();
  Led::fillRange(0,pixels,min(C::stripMeterCap,int(level)),
                 min(C::stripMeterCap,int(C::stripMeterScale)-int(level)),0);
  Led::show();
}

void requestRestore() {stripRestoreAtMs=millis()+C::stripRestoreDelayMs;}

void cancelRestore() {stripRestoreAtMs=0;}

void serviceDeferred() {
  if(!Runtime::busy() && stripRestoreAtMs && int32_t(millis()-stripRestoreAtMs)>=0) {
    if(gripHolding()) {
      stripRestoreAtMs=millis()+500;
      return;
    }
    stripRestoreAtMs=0;
    if(!Runtime::stopped()) setSuspended(false);
    Display::setBrightness(C::screenBrightnessNormal);
  }
}
}

void requestStripRestore() {Lighting::requestRestore();}
void cancelStripRestore() {Lighting::cancelRestore();}
void serviceDeferred() {Lighting::serviceDeferred();}
