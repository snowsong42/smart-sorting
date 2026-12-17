#pragma once
#include <Arduino.h>
#include "drivers/camera.h"

// 视觉业务：相机请求、目标筛选、质量门槛、空台/不稳判断与暂时忽略。
namespace Vision {
using CameraLink::Channel;
using CameraLink::Target;

void begin();

bool selected(Target& target,Channel channel=Channel::Tray);
uint8_t sceneStatus(Channel channel=Channel::Tray);
uint8_t eventCount();
uint8_t receivedCount();
uint8_t finishedCount();
bool at(uint8_t index,Target& target);
bool linkUp(Channel channel=Channel::Tray);
void requestFresh(Channel channel=Channel::Tray);
uint16_t requestNumber(Channel channel=Channel::Tray);
bool complete(uint8_t result,Channel channel=Channel::Tray);

bool nearPixel(const Target& target,uint16_t x10,uint16_t y10);
void ignoreTarget(uint16_t x10,uint16_t y10);
void clearIgnoredTarget();
}
