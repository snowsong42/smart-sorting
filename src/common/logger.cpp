#include "common/logger.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

namespace {
// 比赛时可以不接电脑。CDC 拥塞时丢日志，避免阻塞运动。
class BoundedCdc : public Print {
 public:
  void setOutput(Print* value) {output=value;}
  size_t write(uint8_t c) override {return write(&c,1);}
  size_t write(const uint8_t *data,size_t len) override {
    if(!output) return len;
    const uint32_t start=micros();
    size_t sent=0;
    while(sent<len) {
      const int freeBytes=output->availableForWrite();
      if(freeBytes<=0) {
        if(congested || micros()-start>=2000) {congested=true;break;}
        continue;
      }
      congested=false;
      const size_t count=min(size_t(freeBytes),len-sent);
      const size_t written=output->write(data+sent,count);
      if(!written) break;
      sent+=written;
    }
    return sent;
  }
 private:
  Print* output=nullptr;
  bool congested=false;
};

// 回放缓存：比赛版特化为空（零存储零代码），调试版保留 32×96 文本+时间戳。
template<bool Enabled>
struct NoticeRing {
  char text[noticeLines][noticeWidth];
  uint32_t time[noticeLines];
  uint8_t count=0,next=0;
  void add(const char* line) {
    char* slot=text[next];
    strncpy(slot,line,noticeWidth-1);slot[noticeWidth-1]='\0';
    time[next]=millis();
    const uint8_t index=next;
    next=uint8_t((next+1)%noticeLines);
    if(count<noticeLines) ++count;
    {
      motionLog().print('[');motionLog().print(time[index]);motionLog().print("ms] ");
      motionLog().println(slot);
    }
  }
  void print() {
    motionLog().print("LOG lines=");motionLog().print(count);
    motionLog().println();
    for(uint8_t i=0;i<count;++i) {
      const uint8_t index=uint8_t((next+noticeLines-count+i)%noticeLines);
      motionLog().print('[');motionLog().print(time[index]);motionLog().print("ms] ");
      motionLog().println(text[index]);
    }
  }
};
template<> struct NoticeRing<false> {
  void add(const char*) {}
  void print() {}
};
NoticeRing<C::hostFeedback> ring;
}

Print& motionLogOutput() {
  if constexpr(C::hostFeedback) {
    static BoundedCdc output;
    return output;
  }
  else return nullLog;
}

void setLoggerOutput(Print* output) {
  if constexpr(C::hostFeedback)
    static_cast<BoundedCdc&>(motionLogOutput()).setOutput(output);
}

void noticeImpl(const char* text) {ring.add(text);}

void noticefImpl(const char* format,...) {
  if constexpr(C::hostFeedback) {
    char buffer[noticeWidth];
    va_list args;va_start(args,format);
    const int len=vsnprintf(buffer,sizeof(buffer),format,args);
    va_end(args);
    if(len>=int(sizeof(buffer))-1) {   // 单行截断时显式标记，不静默
      buffer[noticeWidth-4]='.';buffer[noticeWidth-3]='.';buffer[noticeWidth-2]='.';
    }
    ring.add(buffer);
  }
}

void printNoticeLogImpl() {ring.print();}
