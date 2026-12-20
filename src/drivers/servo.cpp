#include "drivers/servo.h"
#include "common/board.h"
#include "config.h"
#include <Servo.h>

namespace {
Servo servo;
int16_t servoPulse=C::servoStartUs;
bool servoAttached=false;
bool touchIdleHigh[3]={true,true,true};
int8_t touchPinLock=-1;
uint8_t touchIgnoreMask=C::touchIgnoreMask;
}

namespace ServoDriver {
void begin(int16_t startUs) {
  // 上电只记录名义值，不 attach、不输出脉宽；等回零（或首条 Z 命令）再驱动。
  // 回零时 beginHoming() 会直接写入 homingZUs(1680)，上电不再先到 servoStartUs(1580)。
  servoPulse=startUs;
}
int16_t pulseUs() {return servoPulse;}
void attachAt(int16_t us) {
  if(!servoAttached) {
    servo.attach(Board::servoPwm,us);
    servoAttached=true;
  }
}
void writeUs(int16_t us) {
  attachAt(us);
  servo.writeMicroseconds(us);
  servoPulse=us;
}
int16_t writeAndRead(int16_t us) {
  attachAt(us);
  servo.writeMicroseconds(us);
  servoPulse=servo.readMicroseconds();
  return servoPulse;
}

void beginContact() {
  for(uint8_t i=0;i<3;++i) pinMode(Board::touchPins[i],INPUT_PULLUP);
  for(uint8_t i=0;i<3;++i) touchIdleHigh[i]=true;
}
bool rawHigh(uint8_t i) {return digitalRead(Board::touchPins[i])!=LOW;}
const char* contactName(uint8_t i) {return i==0?"PC0":(i==1?"PC1":"PC4");}
uint8_t contactMask() {
  uint8_t mask=0;
  for(uint8_t i=0;i<3;++i) {
    if(touchPinLock>=0 && i!=uint8_t(touchPinLock)) continue;
    if(touchIgnoreMask&(uint8_t(1U)<<i)) continue;
    if(rawHigh(i)!=touchIdleHigh[i]) mask|=uint8_t(1U<<i);
  }
  return mask;
}
bool contacted() {return contactMask()!=0;}
int8_t contactPin() {
  const uint8_t mask=contactMask();
  for(uint8_t i=0;i<3;++i) if(mask&(1U<<i)) return int8_t(i);
  return -1;
}
}
