#pragma once
#include <Arduino.h>

// WS2812 灯带底层，只做实际像素控制。
namespace Led {
bool begin();
void setBrightness(uint8_t value);
void setPixel(uint16_t index,uint8_t r,uint8_t g,uint8_t b);
void fill(uint8_t r,uint8_t g,uint8_t b);
void fillRange(uint16_t first,uint16_t count,uint8_t r,uint8_t g,uint8_t b);
void clear();
void show();
void off();
}
