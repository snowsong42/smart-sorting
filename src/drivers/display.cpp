#include "drivers/display.h"
#include "common/board.h"
#include "config.h"

namespace {
Uart screenSerial(Board::screenRx,Board::screenTx);
uint8_t screenRx[64]={},screenUsed=0,screenExpected=0;
uint32_t screenRxBytes=0,screenGoodFrames=0;
uint32_t screenTouchBadCrc=0;
uint32_t screenInvalidLength=0;
uint32_t screenLastMs=0;
constexpr uint16_t brightnessAddress=0x7001;
constexpr uint8_t keyQueueSize=4;
uint16_t keyQueue[keyQueueSize]={};
uint8_t keyHead=0,keyCount=0;

void pushKey(uint16_t key) {
  if(keyCount>=keyQueueSize) return;
  keyQueue[(keyHead+keyCount)%keyQueueSize]=key;
  ++keyCount;
}
}

namespace Display {
void begin() {
  screenSerial.begin(C::baud);
}

uint16_t crc16(const uint8_t* bytes,size_t n) {
  uint16_t crc=0xFFFF;
  for(size_t i=0;i<n;++i) {
    crc^=bytes[i];
    for(uint8_t b=0;b<8;++b) crc=(crc&1)?(crc>>1)^0xA001:crc>>1;
  }
  return crc;
}

void writeWord(uint16_t address,uint16_t value) {
  uint8_t p[10]={0x5A,0xA5,7,0x10,uint8_t(address>>8),uint8_t(address),
                 uint8_t(value>>8),uint8_t(value),0,0};
  const uint16_t crc=crc16(p+3,5);p[8]=uint8_t(crc);p[9]=uint8_t(crc>>8);
  screenSerial.write(p,sizeof(p));
}

void setBrightness(uint8_t value) {writeWord(brightnessAddress,value);}

bool writable() {return screenSerial.availableForWrite()>=10;}

void acceptByte(uint8_t value) {
  ++screenRxBytes;
  if(screenUsed && millis()-screenLastMs>40) screenUsed=0;
  screenLastMs=millis();
  if(screenUsed==0) {if(value==0x5A) screenRx[screenUsed++]=value;return;}
  if(screenUsed==1) {
    if(value==0xA5) {screenRx[1]=value;screenUsed=2;}
    else screenUsed=value==0x5A?1:0;
    return;
  }
  if(screenUsed==2) {
    if(value<4 || value>sizeof(screenRx)-3) {++screenInvalidLength;screenUsed=0;return;}
    screenRx[2]=value;screenExpected=value+3;screenUsed=3;return;
  }
  screenRx[screenUsed++]=value;
  if(screenUsed!=screenExpected) return;
  const uint16_t got=uint16_t(screenRx[screenUsed-2])|(uint16_t(screenRx[screenUsed-1])<<8);
  const uint16_t want=crc16(screenRx+3,screenRx[2]-2);
  if(screenRx[3]==0x41 && got!=want) ++screenTouchBadCrc;
  if(got==want && screenRx[2]==7 && screenRx[3]==0x41 &&
     screenRx[4]==0xFF && screenRx[5]==0xFF) {
    ++screenGoodFrames;
    const uint16_t key=(uint16_t(screenRx[6])<<8)|screenRx[7];
    screenUsed=0;
    pushKey(key);
    return;
  }
  screenUsed=0;
}

void service() {
  while(screenSerial.available()) acceptByte(uint8_t(screenSerial.read()));
}

bool readKey(uint16_t& key) {
  if(!keyCount) return false;
  key=keyQueue[keyHead];
  keyHead=uint8_t((keyHead+1)%keyQueueSize);
  --keyCount;
  return true;
}

uint32_t rxBytes() {return screenRxBytes;}
uint32_t goodFrames() {return screenGoodFrames;}
uint32_t touchBadCrc() {return screenTouchBadCrc;}
uint32_t invalidLength() {return screenInvalidLength;}
}
