#include "drivers/servo.h"
#include "common/board.h"
#include "config.h"
#include <Servo.h>

namespace {
Servo servo;
int16_t servoPulse=C::servoStartUs;
bool touchIdleHigh[3]={true,true,true};
int8_t touchPinLock=-1;
uint8_t touchIgnoreMask=C::touchIgnoreMask;
}

namespace ServoDriver {
void begin(int16_t startUs) {
  servo.attach(Board::servoPwm,startUs);
  servo.writeMicroseconds(startUs);
  servoPulse=servo.readMicroseconds();
}
int16_t pulseUs() {return servoPulse;}
void writeUs(int16_t us) {
  servo.writeMicroseconds(us);
  servoPulse=us;
}
int16_t writeAndRead(int16_t us) {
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
