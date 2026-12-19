#include "common/diag.h"
#include "common/logger.h"
#include "config.h"

// 高密度诊断实现。比赛版（hostFeedback=false）经 if constexpr 全部
// 裁掉：环形槽不分配、记录点不执行、字符串不进 Flash。
namespace Diag {
namespace {

constexpr uint8_t kGripSlots=32,kXySlots=32;
constexpr uint8_t kFlushBatch=4;   // 每次主循环最多发送的快照行数

struct GripSnap {
  uint32_t ms;
  int32_t raw;
  int16_t rpm;
  uint16_t ma;
  uint8_t source,homeFlags,flags,fresh;
};
struct XySnap {
  uint32_t ms;
  int32_t x,y;
  int16_t rpm1,rpm2;
  uint8_t flags1,flags2,state;
};

template<bool Enabled>
struct Recorder {
  GripSnap grip[kGripSlots];
  XySnap xy[kXySlots];
  uint8_t gripNext=0,xyNext=0;
  uint32_t dropped=0,seq=0;

  void gripSample(uint8_t source,uint8_t homeFlags,uint8_t flags,
                  int32_t raw,int16_t rpm,uint16_t ma,uint8_t freshBits) {
    GripSnap& s=grip[gripNext];
    s.ms=millis();s.raw=raw;s.rpm=rpm;s.ma=ma;
    s.source=source;s.homeFlags=homeFlags;s.flags=flags;s.fresh=freshBits;
    gripNext=uint8_t((gripNext+1)%kGripSlots);
    if(gripNext==0) ++dropped;   // 环形覆盖即丢弃计数
  }
  void gripSeekEnd(uint8_t source,uint8_t outcome,uint8_t found) {
    // 结束事件独立成行，优先级最高：直接发送不进环。
    motionLog().print("GS! src=");motionLog().print(source);
    motionLog().print(" outcome=");motionLog().print(outcome);
    motionLog().print(" found=");motionLog().println(found);
  }
  void xySample(int32_t x,int32_t y,int16_t rpm1,int16_t rpm2,
                uint8_t flags1,uint8_t flags2,uint8_t state) {
    XySnap& s=xy[xyNext];
    s.ms=millis();s.x=x;s.y=y;s.rpm1=rpm1;s.rpm2=rpm2;
    s.flags1=flags1;s.flags2=flags2;s.state=state;
    xyNext=uint8_t((xyNext+1)%kXySlots);
    if(xyNext==0) ++dropped;
  }
  void service() {
    // 先发夹爪（第一优先级），再发 XY；每次有限行数。
    static uint8_t gripRead=0,xyRead=0;
    uint8_t sent=0;
    while(gripRead!=gripNext && sent<kFlushBatch) {
      const GripSnap& s=grip[gripRead];
      motionLog().print("GS t=");motionLog().print(s.ms);
      motionLog().print(" src=");motionLog().print(s.source);
      motionLog().print(" h=");motionLog().print(s.homeFlags);
      motionLog().print(" f=");motionLog().print(s.flags);
      motionLog().print(" raw=");motionLog().print(s.raw);
      motionLog().print(" rpm=");motionLog().print(s.rpm);
      motionLog().print(" ma=");motionLog().print(s.ma);
      motionLog().print(" fr=");motionLog().println(s.fresh);
      gripRead=uint8_t((gripRead+1)%kGripSlots);++sent;
    }
    while(xyRead!=xyNext && sent<kFlushBatch) {
      const XySnap& s=xy[xyRead];
      motionLog().print("XY t=");motionLog().print(s.ms);
      motionLog().print(" x=");motionLog().print(s.x);
      motionLog().print(" y=");motionLog().print(s.y);
      motionLog().print(" rpm=");motionLog().print(s.rpm1);
      motionLog().print(',');motionLog().print(s.rpm2);
      motionLog().print(" fl=");motionLog().print(s.flags1);
      motionLog().print(',');motionLog().print(s.flags2);
      motionLog().print(" st=");motionLog().println(s.state);
      xyRead=uint8_t((xyRead+1)%kXySlots);++sent;
    }
    if(dropped) {   // 丢弃计数可见，不静默
      motionLog().print("GD drop=");motionLog().println(dropped);
      dropped=0;
    }
  }
};
template<> struct Recorder<false> {
  void gripSample(uint8_t,uint8_t,uint8_t,int32_t,int16_t,uint16_t,uint8_t) {}
  void gripSeekEnd(uint8_t,uint8_t,uint8_t) {}
  void xySample(int32_t,int32_t,int16_t,int16_t,uint8_t,uint8_t,uint8_t) {}
  void service() {}
};
Recorder<C::hostFeedback> recorder;
}
}

namespace Diag {
void gripSample(uint8_t source,uint8_t homeFlags,uint8_t flags,
                int32_t raw,int16_t rpm,uint16_t ma,uint8_t freshBits) {
  recorder.gripSample(source,homeFlags,flags,raw,rpm,ma,freshBits);
}
void gripSeekEnd(uint8_t source,uint8_t outcome,uint8_t found) {
  recorder.gripSeekEnd(source,outcome,found);
}
void xySample(int32_t x,int32_t y,int16_t rpm1,int16_t rpm2,
              uint8_t flags1,uint8_t flags2,uint8_t state) {
  recorder.xySample(x,y,rpm1,rpm2,flags1,flags2,state);
}
void service() {recorder.service();}
}