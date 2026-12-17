#pragma once
#include <Arduino.h>

// LT7589A 屏幕：底层串口、帧校验、亮度与按键事件。
namespace Display {
constexpr uint16_t stopKey=0x000D;

void begin();
void service();
void writeWord(uint16_t address,uint16_t value);
void setBrightness(uint8_t value);
bool writable();
bool readKey(uint16_t& key);
void acceptByte(uint8_t value);
uint16_t crc16(const uint8_t* bytes,size_t n);
uint32_t rxBytes();
uint32_t goodFrames();
uint32_t touchBadCrc();
uint32_t invalidLength();
}
