#pragma once
#include <Arduino.h>
#include "config.h"

// 灯带业务策略：待机亮度、相机补光、夹爪电流颜色与回零关灯。
namespace Lighting {
void begin();
void setBrightness(uint8_t value);
void setSuspended(bool value);
void trayLight();
void setCam2Light(bool on);
void endVisionLighting();
void setMeter(uint16_t value,uint16_t full,uint8_t pixels=C::stripMeterPixels,bool duringClose=false);
void requestRestore();
void cancelRestore();
void serviceDeferred();
}

void requestStripRestore();
void cancelStripRestore();
void serviceDeferred();
