#include "drivers/led.h"
#include "common/board.h"
#include "config.h"
#include <Adafruit_NeoPixel.h>

namespace {
Adafruit_NeoPixel strip(C::stripPixelCount,Board::ledStrip,NEO_GRB+NEO_KHZ800);
}

namespace Led {
bool begin() {return strip.begin();}
void setBrightness(uint8_t value) {strip.setBrightness(value);}
void setPixel(uint16_t index,uint8_t r,uint8_t g,uint8_t b) {
  strip.setPixelColor(index,strip.Color(r,g,b));
}
void fill(uint8_t r,uint8_t g,uint8_t b) {strip.fill(strip.Color(r,g,b));}
void fillRange(uint16_t first,uint16_t count,uint8_t r,uint8_t g,uint8_t b) {
  strip.fill(strip.Color(r,g,b),first,count);
}
void clear() {strip.clear();}
void show() {strip.show();}
void off() {strip.clear();strip.show();}
}
