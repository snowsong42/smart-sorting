#include "common/diag.h"
#include "common/logger.h"
#include "config.h"
#include <stdio.h>

namespace Diag {
namespace {

constexpr uint8_t kFlushBatch=4;

struct GripSnap {
  uint32_t seq,ms;
  int32_t raw;
  int16_t rpm;
  uint16_t ma;
  uint8_t source,homeFlags,flags,fresh;
};
struct XySnap {
  uint32_t seq,ms;
  int32_t x,y;
  int16_t rpm1,rpm2;
  uint8_t flags1,flags2,state,fresh;
};
struct SeekEnd {
  uint32_t seq,ms;
  uint8_t source,outcome,found;
};

template<class T,uint8_t N>
struct Queue {
  T slots[N];
  uint8_t head=0,count=0;

  const T& front() const {return slots[head];}
  void pop() {head=uint8_t((head+1)%N);--count;}
  void push(const T& value,uint32_t& dropped) {
    if(count==N) {pop();++dropped;}
    slots[(head+count)%N]=value;
    ++count;
  }
  uint32_t age(uint32_t latest) const {return count?latest-front().seq:0;}
};

template<bool Enabled>
struct Recorder {
  Queue<GripSnap,32> grip;
  Queue<XySnap,32> xy;
  Queue<SeekEnd,8> ends;  // 高频采样不能挤掉寻挡结论
  uint32_t dropped=0,nextSeq=1;
  uint32_t blockedMs=0;
  bool blocked=false;

  void gripSample(uint8_t source,uint8_t homeFlags,uint8_t flags,
                  int32_t raw,int16_t rpm,uint16_t ma,uint8_t freshBits) {
    grip.push({nextSeq++,millis(),raw,rpm,ma,source,homeFlags,flags,freshBits},dropped);
  }
  void gripSeekEnd(uint8_t source,uint8_t outcome,uint8_t found) {
    ends.push({nextSeq++,millis(),source,outcome,found},dropped);
  }
  void xySample(int32_t x,int32_t y,int16_t rpm1,int16_t rpm2,
                uint8_t flags1,uint8_t flags2,uint8_t state,uint8_t freshBits) {
    xy.push({nextSeq++,millis(),x,y,rpm1,rpm2,flags1,flags2,state,freshBits},dropped);
  }

  bool submit(const char* line,size_t length) {
    if(tryDiagnosticLine(line,length)) return true;
    // CDC 断开时仍可能报告有空间。退避期间不重复格式化队首。
    blockedMs=millis();
    blocked=true;
    return false;
  }

  template<class Q,class... Args>
  bool send(Q& q,const char* format,Args... args) {
    char line[diagnosticLineSize];
    const int n=snprintf(line,sizeof(line),format,args...);
    if(n<=0 || n>=int(sizeof(line))) ++dropped;
    else if(!submit(line,size_t(n))) return false;
    q.pop();
    return true;
  }

  void service() {
    if(blocked && millis()-blockedMs<C::diagRetryMs) return;
    blocked=false;
    // 即使队列已空，也需要续完上一次短写的尾部。
    if(!diagnosticOutputReady()) return;
    uint8_t sent=0;
    if(dropped) {
      char line[32];
      const int n=snprintf(line,sizeof(line),"GD drop=%lu\r\n",(unsigned long)dropped);
      if(n<=0 || n>=int(sizeof(line)) || !submit(line,size_t(n))) return;
      dropped=0;
      ++sent;
    }
    for(;sent<kFlushBatch;++sent) {
      // nextSeq 与队首之差越大，记录越早。无符号减法允许序号回绕。
      const uint32_t g=grip.age(nextSeq),x=xy.age(nextSeq),e=ends.age(nextSeq);
      if(!g && !x && !e) break;
      if(g>=x && g>=e) {
        const auto& s=grip.front();
        if(!send(grip,"GS t=%lu src=%u h=%u f=%u raw=%ld rpm=%d ma=%u fr=%u seq=%lu\r\n",
                 (unsigned long)s.ms,unsigned(s.source),unsigned(s.homeFlags),unsigned(s.flags),
                 long(s.raw),int(s.rpm),unsigned(s.ma),unsigned(s.fresh),(unsigned long)s.seq)) break;
      } else if(x>=e) {
        const auto& s=xy.front();
        if(!send(xy,"XY t=%lu x=%ld y=%ld rpm=%d,%d fl=%u,%u st=%u fr=%u seq=%lu\r\n",
                 (unsigned long)s.ms,long(s.x),long(s.y),int(s.rpm1),int(s.rpm2),
                 unsigned(s.flags1),unsigned(s.flags2),unsigned(s.state),
                 unsigned(s.fresh),(unsigned long)s.seq)) break;
      } else {
        const auto& s=ends.front();
        if(!send(ends,"GS! src=%u outcome=%u found=%u t=%lu seq=%lu\r\n",
                 unsigned(s.source),unsigned(s.outcome),unsigned(s.found),
                 (unsigned long)s.ms,(unsigned long)s.seq)) break;
      }
    }
  }
};
template<> struct Recorder<false> {
  void gripSample(uint8_t,uint8_t,uint8_t,int32_t,int16_t,uint16_t,uint8_t) {}
  void gripSeekEnd(uint8_t,uint8_t,uint8_t) {}
  void xySample(int32_t,int32_t,int16_t,int16_t,uint8_t,uint8_t,uint8_t,uint8_t) {}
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
              uint8_t flags1,uint8_t flags2,uint8_t state,uint8_t freshBits) {
  recorder.xySample(x,y,rpm1,rpm2,flags1,flags2,state,freshBits);
}
void service() {recorder.service();}
}
