#pragma once
#include <Arduino.h>

// Z 轴舵机 PWM 输出与三路触底检测（压到位开关）。
namespace ServoDriver {
void begin(int16_t startUs);
int16_t pulseUs();
void writeUs(int16_t us);
int16_t writeAndRead(int16_t us);

void beginContact();
bool rawHigh(uint8_t i);
const char* contactName(uint8_t i);
uint8_t contactMask();
bool contacted();
int8_t contactPin();
}
