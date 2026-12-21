#include "drivers/camera.h"
#include "common/board.h"
#include <Wire.h>
#include <stdio.h>

namespace CameraLink {
namespace {
constexpr uint8_t kAddress=0x42, kFrame=32;
constexpr uint32_t kHandshakeTimeoutMs=1500;
TwoWire cameraWire1(PB9,PB8);
TwoWire cameraWire2(PB11,PB10);
constexpr uint8_t kCameraCount=2;
struct Catalog {
  Target items[maxPerCamera];
  uint16_t scan=0,valid=0;
  uint8_t expected=0,reason=0;
  bool begun=false,finished=false;
  uint32_t finishedMs=0;
};
struct Link {
  TwoWire *wire;
  volatile uint8_t rx[kFrame]={},rxLength=0,reply[kFrame]={};
  volatile bool pending=false;
  volatile uint32_t received=0,dropped=0;
  uint32_t valid=0,bad=0;
  bool wireReady=false;
  uint8_t wireIdleLevels=0;
  Catalog catalog{};
  Target active{};
  bool activeValid=false,awaitingFreshScene=false;
  bool requestPending=false,donePending=false,sessionReady=false,syncPending=false;
  uint16_t syncScan=0,requestScan=0,doneScan=1000;
  uint8_t doneResult=2,lastSceneStatus=0;
  uint32_t handshakeStarted=0,handshakeTimeouts=0,selectionMs=0;
};
Link links[kCameraCount]={{&cameraWire1},{&cameraWire2}};
uint8_t events=0;
uint8_t indexOf(Channel channel) {return static_cast<uint8_t>(channel);}

uint8_t crc8(const uint8_t *data,uint8_t size) {
  uint8_t crc=0;
  for(uint8_t i=0;i<size;++i) {
    crc^=data[i];
    for(uint8_t b=0;b<8;++b) crc=(crc&0x80)?uint8_t((crc<<1)^7):uint8_t(crc<<1);
  }
  return crc;
}
char hex(uint8_t n) { return n<10?char('0'+n):char('A'+n-10); }
int8_t unhex(char c) {
  if(c>='0'&&c<='9') return c-'0';
  if(c>='A'&&c<='F') return c-'A'+10;
  return -1;
}
uint8_t countBits(uint16_t bits) {
  uint8_t n=0;
  while(bits) {n+=bits&1;bits>>=1;}
  return n;
}
// 形状 1..9，颜色 1..6；group = (shape-1)*6+color = 1..54（形状优先，形状内 6 色）。
uint8_t groupFor(uint8_t shape,uint8_t color) {
  return (shape>=1&&shape<=9&&color>=1&&color<=6)?
    uint8_t((shape-1)*6+color):0;
}
void writeReply(uint8_t index,const char *body) {
  char frame[kFrame]={};
  const int n=snprintf(frame,sizeof(frame),"%s",body);
  if(n<0||n>int(kFrame-4)) return;
  const uint8_t crc=crc8(reinterpret_cast<const uint8_t*>(frame),uint8_t(n));
  frame[n]='*';frame[n+1]=hex(crc>>4);frame[n+2]=hex(crc&15);
  Link &link=links[index];
  noInterrupts();
  for(uint8_t i=0;i<kFrame;++i) link.reply[i]=uint8_t(frame[i]);
  interrupts();
}
void ack(uint8_t cam,uint16_t scan,uint8_t id,uint8_t code) {
  char body[kFrame];
  snprintf(body,sizeof(body),"A,%u,%u,%u,%u",cam,scan,id,code);
  writeReply(cam-1,body);
}
void publishRequest(uint8_t index) {
  const Link &link=links[index];
  char body[kFrame];
  snprintf(body,sizeof(body),"Q,%u,%u,4",unsigned(index+1),unsigned(link.requestScan));
  writeReply(index,body);
}
void done(uint8_t index,uint8_t owner,uint8_t id,uint8_t result) {
  Link &link=links[index];
  const Catalog &cat=link.catalog;
  if(!cat.begun) return;
  char body[kFrame];
  snprintf(body,sizeof(body),"D,%u,%u,%u,%u,%u",unsigned(index+1),
           unsigned(cat.scan),unsigned(owner),unsigned(id),unsigned(result));
  writeReply(index,body);
  link.donePending=true;
  link.handshakeStarted=millis();
  link.doneScan=cat.scan;
  link.doneResult=result;
}
void onReceive(uint8_t index) {
  Link &link=links[index];
  const bool busy=link.pending;
  uint8_t n=0;
  while(link.wire->available()) {
    int b=link.wire->read();
    if(!busy&&n<kFrame) link.rx[n]=uint8_t(b);
    if(n<255) ++n;
  }
  if(!busy&&n>0&&n<=kFrame) {
    link.rxLength=n;link.pending=true;++link.received;
  } else ++link.dropped;
}
void onRequest(uint8_t index) {
  Link &link=links[index];
  uint8_t bytes[kFrame];
  for(uint8_t i=0;i<kFrame;++i) bytes[i]=link.reply[i];
  link.wire->write(bytes,kFrame);
}
void onReceive1(int) {onReceive(0);}
void onRequest1() {onRequest(0);}
void onReceive2(int) {onReceive(1);}
void onRequest2() {onRequest(1);}
bool dec(const char *&p,uint16_t &out,char separator) {
  if(*p<'0'||*p>'9') return false;
  uint32_t n=0;
  do {n=n*10+uint8_t(*p-'0');if(n>65535) return false;++p;}
  while(*p>='0'&&*p<='9');
  if(*p!=separator) return false;
  if(separator) ++p;
  out=uint16_t(n);return true;
}
void process(uint8_t index) {
  Link &link=links[index];
  if(!link.pending) return;
  uint8_t bytes[kFrame],n;
  const uint8_t owner=index+1;
  noInterrupts();
  n=link.rxLength;
  for(uint8_t i=0;i<n;++i) bytes[i]=link.rx[i];
  link.pending=false;interrupts();
  if(n<8||bytes[n-3]!='*') {++link.bad;return;}
  const int8_t h=unhex(char(bytes[n-2])),l=unhex(char(bytes[n-1]));
  if(h<0||l<0||crc8(bytes,n-3)!=uint8_t((h<<4)|l)) {++link.bad;return;}
  char body[kFrame+1]={};
  for(uint8_t i=0;i<n-3;++i) {
    if(bytes[i]<0x20||bytes[i]>0x7E) {++link.bad;return;}
    body[i]=char(bytes[i]);
  }
  if(body[1]!=',') {++link.bad;return;}
  const char type=body[0];
  const char *p=body+2;
  uint16_t cam,scan,f[6]={};
  if(!dec(p,cam,',')||!dec(p,scan,',')||cam!=owner||scan>999) {
    ++link.bad;return;
  }
  if(type=='S') {
    if(!dec(p,f[0],'\0')||f[0]!=0) {++link.bad;return;}
    if(link.syncPending && scan==link.syncScan) {
      link.syncPending=false;link.sessionReady=true;
      if(link.requestPending) publishRequest(index);
    }
    return;
  }
  if(link.syncPending) return;
  if(type=='K') {
    if(!dec(p,f[0],'\0')||f[0]>2) {++link.bad;return;}
    if(link.donePending && link.doneScan==scan && link.doneResult==f[0]) {
      link.donePending=false;
      if(link.requestPending) publishRequest(index); else ack(owner,scan,254,0);
    } else if(!link.requestPending && link.awaitingFreshScene && link.doneScan==scan && link.doneResult==f[0]) {
      ack(owner,scan,254,0);
    }
    return;
  }
  Catalog &cat=link.catalog;
  if(!link.requestPending || scan!=link.requestScan || link.donePending) {
    if(!link.requestPending && !link.donePending && !link.awaitingFreshScene && type=='E' && cat.finished && scan==cat.scan &&
       dec(p,f[0],'\0') && f[0]==cat.expected) ack(owner,scan,255,0);
    return;
  }
  if(type=='B') {
    if(!dec(p,f[0],',')||!dec(p,f[1],'\0')||f[0]>maxPerCamera||f[1]>2) {++link.bad;return;}
    if(link.activeValid) {ack(owner,scan,0,3);return;}
    if(link.awaitingFreshScene) {
      link.catalog=Catalog{};
      link.awaitingFreshScene=false;
    }
    if(!cat.begun||cat.scan!=scan||cat.expected!=f[0]) {
      cat=Catalog{};cat.scan=scan;cat.expected=uint8_t(f[0]);
      cat.reason=uint8_t(f[1]);cat.begun=true;++events;
    }
    ack(owner,scan,0,0);++link.valid;
  } else if(type=='T') {
    for(uint8_t i=0;i<6;++i)
      if(!dec(p,f[i],i==5?'\0':',')) {++link.bad;return;}
    const uint8_t id=uint8_t(f[0]);
    if(!cat.begun||cat.scan!=scan||cat.finished||
       f[0]<1||f[0]>cat.expected||f[1]>6400||f[2]>4800||
       f[3]>15||f[4]>6||f[5]>100) {
      ack(owner,scan,id,2);++link.bad;return;
    }
    Target t;
    t.x10=f[1];t.y10=f[2];t.camera=owner;t.id=id;
    t.shape=uint8_t(f[3]);t.color=uint8_t(f[4]);
    t.quality=uint8_t(f[5]);t.group=groupFor(t.shape,t.color);
    const uint16_t bit=uint16_t(1)<<(id-1);
    if(cat.valid&bit) {
      const Target &old=cat.items[id-1];
      if(old.x10!=t.x10||old.y10!=t.y10||old.shape!=t.shape||
         old.color!=t.color||old.quality!=t.quality) {
        ack(owner,scan,id,2);++link.bad;return;
      }
    } else {
      cat.items[id-1]=t;cat.valid|=bit;++events;
    }
    ack(owner,scan,id,0);++link.valid;
  } else if(type=='E') {
    if(!dec(p,f[0],'\0')||!cat.begun||cat.scan!=scan||f[0]!=cat.expected) {
      ++link.bad;return;
    }
    const bool complete=countBits(cat.valid)==cat.expected;
    if(complete&&!cat.finished) {cat.finished=true;cat.finishedMs=millis();++events;}
    if(complete) link.requestPending=false;
    ack(owner,scan,255,complete?0:1);++link.valid;
  } else ++link.bad;
}
Selector selector=nullptr;
void selectNext(uint8_t index) {
  Link &link=links[index];
  if(link.activeValid||link.awaitingFreshScene) return;
  const Catalog &cat=link.catalog;
  if(!cat.finished || millis()-cat.finishedMs<120) return;
  Target best{};
  uint8_t chosenId=0,scene=3;
  if(selector) selector(index,cat.items,cat.valid,cat.expected,cat.reason,chosenId,scene);
  if(chosenId<1 || chosenId>cat.expected ||
     !(cat.valid&(uint16_t(1)<<(chosenId-1)))) {
    link.lastSceneStatus=scene;
    done(index,0,0,2);
    link.awaitingFreshScene=true;++events;return;
  }
  best=cat.items[chosenId-1];
  link.active=best;link.activeValid=true;link.selectionMs=millis();++events;
  link.lastSceneStatus=1;
}
}
void setSelector(Selector value) {selector=value;}
void begin() {
  const uint32_t scl[kCameraCount]={Board::camera1Scl,Board::camera2Scl};
  const uint32_t sda[kCameraCount]={Board::camera1Sda,Board::camera2Sda};
  I2C_TypeDef *const ports[kCameraCount]={I2C1,I2C2};
  void (*const receivers[kCameraCount])(int)={onReceive1,onReceive2};
  void (*const senders[kCameraCount])()={onRequest1,onRequest2};
  for(uint8_t index=0;index<kCameraCount;++index) {
    Link &link=links[index];
    pinMode(scl[index],INPUT_PULLDOWN);
    pinMode(sda[index],INPUT_PULLDOWN);
    delayMicroseconds(300);
    link.wireIdleLevels=uint8_t((digitalRead(scl[index])?1:0)|(digitalRead(sda[index])?2:0));
    link.wire->begin(kAddress,false,false);
    link.wire->onReceive(receivers[index]);
    link.wire->onRequest(senders[index]);
    link.wireReady=(ports[index]->CR1&0x0001U) && (ports[index]->OAR1&0x8000U);
  }
}
bool linkUp(Channel channel) {return links[indexOf(channel)].wireReady;}
void service() {
  for(uint8_t index=0;index<kCameraCount;++index) {
    Link &link=links[index];
    process(index);
    if((link.syncPending || link.donePending) && link.requestPending &&
       millis()-link.handshakeStarted>=kHandshakeTimeoutMs) {
      link.syncPending=false;link.donePending=false;link.sessionReady=true;
      ++link.handshakeTimeouts;
      publishRequest(index);
    }
    selectNext(index);
  }
}
uint8_t sceneStatus(Channel channel) {return links[indexOf(channel)].lastSceneStatus;}
uint16_t requestNumber(Channel channel) {return links[indexOf(channel)].requestScan;}
uint8_t eventCount() {return events;}
uint8_t receivedCount(Channel channel) {return countBits(links[indexOf(channel)].catalog.valid);}
uint8_t finishedCount(Channel channel) {return uint8_t(links[indexOf(channel)].catalog.finished);}
bool at(uint8_t index,Target &out,Channel channel) {
  const Catalog &cat=links[indexOf(channel)].catalog;
  for(uint8_t id=0;id<cat.expected;++id) {
    if(!(cat.valid&(uint16_t(1)<<id))) continue;
    if(index==0) {out=cat.items[id];return true;}
    --index;
  }
  return false;
}
uint8_t catalogReason(Channel channel) {return links[indexOf(channel)].catalog.reason;}
uint8_t catalogExpected(Channel channel) {return links[indexOf(channel)].catalog.expected;}
bool selected(Target &out,Channel channel) {
  const Link &link=links[indexOf(channel)];
  if(!link.activeValid) return false;
  out=link.active;return true;
}
void requestFresh(Channel channel) {
  const uint8_t index=indexOf(channel);
  Link &link=links[index];
  link.requestScan=uint16_t(link.requestScan%999+1);
  link.requestPending=true;link.lastSceneStatus=0;
  if(link.catalog.begun && link.activeValid && !link.donePending) done(index,0,0,2);
  link.awaitingFreshScene=link.donePending;
  link.activeValid=false;
  link.catalog=Catalog{};
  if(!link.sessionReady && !link.syncPending) {
    char body[kFrame];
    link.syncPending=true;link.syncScan=link.requestScan;link.handshakeStarted=millis();
    snprintf(body,sizeof(body),"R,%u,%u,4",unsigned(index+1),unsigned(link.syncScan));
    writeReply(index,body);
  } else if(!link.syncPending && !link.donePending) {
    publishRequest(index);
  }
  ++events;
}
bool complete(uint8_t result,Channel channel) {
  const uint8_t index=indexOf(channel);
  Link &link=links[index];
  if(!link.activeValid || result>1) return false;
  done(index,link.active.camera,link.active.id,result);
  link.activeValid=false;link.awaitingFreshScene=true;++events;
  return true;
}
void printStatus(Print &out) {
  for(uint8_t index=0;index<kCameraCount;++index) {
    const Link &link=links[index];
    const Catalog &cat=link.catalog;
    out.print(index==0?"CAM selected=":"INSPECT selected=");out.print(link.activeValid);
    out.print(" request=");out.print(link.requestScan);
    out.print(" pending=");out.print(link.requestPending);
    out.print(" scene=");out.print(link.lastSceneStatus);
    out.print(" sync=");out.print(link.syncPending);
    out.print(" done_pending=");out.print(link.donePending);
    out.print(" handshake_timeouts=");out.print(link.handshakeTimeouts);
    if(link.activeValid) {
      const Target &t=link.active;
      out.print(" cam=");out.print(t.camera);
      out.print(" id=");out.print(t.id);
      out.print(" u10=");out.print(t.x10);
      out.print(" v10=");out.print(t.y10);
      out.print(" shape=");out.print(t.shape);
      out.print(" color=");out.print(t.color);
      out.print(" quality=");out.print(t.quality);
      out.print(" age_ms=");out.print(millis()-link.selectionMs);
    }
    out.println();
    out.print("CAM");out.print(index+1);
    out.print(" slave=");out.print(link.wireReady);
    out.print(" idle=0x");out.print(link.wireIdleLevels,HEX);
    out.print(" scan=");out.print(cat.scan);
    out.print(" items=");out.print(countBits(cat.valid));
    out.print('/');out.print(cat.expected);
    out.print(" finished=");out.print(cat.finished);
    out.print(" rx=");out.print(link.received);
    out.print(" dropped=");out.print(link.dropped);
    out.print(" valid=");out.print(link.valid);
    out.print(" bad=");out.println(link.bad);
  }
}
}
