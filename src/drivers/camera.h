#pragma once
#include <Arduino.h>

namespace CameraLink {
enum class Channel : uint8_t { Tray, Inspection };
constexpr uint8_t maxPerCamera = 16;
struct Target {
  uint16_t x10=0, y10=0;
  uint8_t camera=0, id=0, shape=0, color=0, group=0, quality=0;
};
using Selector=bool(*)(uint8_t index,const Target* items,uint16_t valid,
                       uint8_t expected,uint8_t reason,uint8_t& chosenId,uint8_t& scene);
void setSelector(Selector selector);
void begin();
void service();
uint8_t eventCount();
uint8_t receivedCount(Channel channel=Channel::Tray);
uint8_t finishedCount(Channel channel=Channel::Tray);
bool at(uint8_t index, Target &target, Channel channel=Channel::Tray);
uint8_t catalogReason(Channel channel=Channel::Tray);
uint8_t catalogExpected(Channel channel=Channel::Tray);
bool selected(Target &target,Channel channel=Channel::Tray);
void requestFresh(Channel channel=Channel::Tray);
uint8_t sceneStatus(Channel channel=Channel::Tray);
uint16_t requestNumber(Channel channel=Channel::Tray);
bool linkUp(Channel channel=Channel::Tray);
bool complete(uint8_t result,Channel channel=Channel::Tray);
void printStatus(Print &out);
}
