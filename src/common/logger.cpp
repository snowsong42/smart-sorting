#include "common/logger.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

namespace {
// 比赛时可以不接电脑。CDC 拥堵时丢日志，避免阻塞运动。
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

char noticeText[noticeLines][noticeWidth];
uint32_t noticeTime[noticeLines];
uint8_t noticeCount=0,noticeNext=0;
}

void setLoggerOutput(Print* output) {
  static_cast<BoundedCdc&>(motionLog()).setOutput(output);
}

Print& motionLog() {
  static BoundedCdc output;
  return output;
}

void notice(const char* text) {
  char* slot=noticeText[noticeNext];
  strncpy(slot,text,noticeWidth-1);slot[noticeWidth-1]='\0';
  noticeTime[noticeNext]=millis();
  const uint8_t index=noticeNext;
  noticeNext=uint8_t((noticeNext+1)%noticeLines);
  if(noticeCount<noticeLines) ++noticeCount;
  {
    motionLog().print('[');motionLog().print(noticeTime[index]);motionLog().print("ms] ");
    motionLog().println(slot);
  }
}

void noticef(const char* format,...) {
  char buffer[noticeWidth];
  va_list args;va_start(args,format);
  vsnprintf(buffer,sizeof(buffer),format,args);
  va_end(args);notice(buffer);
}

void printNoticeLog() {
  motionLog().print("LOG lines=");motionLog().print(noticeCount);
  motionLog().println();
  for(uint8_t i=0;i<noticeCount;++i) {
    const uint8_t index=uint8_t((noticeNext+noticeLines-noticeCount+i)%noticeLines);
    motionLog().print('[');motionLog().print(noticeTime[index]);motionLog().print("ms] ");
    motionLog().println(noticeText[index]);
  }
}
