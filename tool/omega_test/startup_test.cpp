#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <initializer_list>

// Host-only hardware substitution for the startup state machine.
using pin_size_t=int;
struct Uart {
  Uart(){}
  Uart(int,int){}
  int available(){return 0;}
  int read(){return 0;}
  int availableForWrite(){return 64;}
  void write(const uint8_t*,unsigned){}
  void begin(int){}
  void flush(){}
};
struct Print {
  virtual size_t write(uint8_t) {return 1;}
  virtual size_t write(const uint8_t*,size_t n) {return n;}
  template<class... T> void print(T...) {}
  template<class... T> void println(T...) {}
} Serial;
// motionLog 由 logger.h 的 inline 版本接管；宿主端用函数 mock，
// 解除宏后 notice/noticef 调用下面的空实现。
enum {PC0,PC1,PC4,PD14,PB8,PB9,PB10,PB11,PD5,PD6,PD8,PD9,PD0,PD1,
      PE9,PA1,PA9,PA10,PA9_ALT1,PA10_ALT1,OUTPUT,HIGH,LOW=0,
      INPUT_PULLUP,INPUT_PULLDOWN,HEX};
uint32_t now=100;
uint32_t millis(){return now;}
void delay(unsigned ms){now+=ms;}
void delayMicroseconds(unsigned){}
void noInterrupts(){}
void interrupts(){}
void pinMode(int,int){}
int digitalRead(int){return 1;}

#include "config.h"
#include "common/logger.h"
#undef notice
#undef noticef
#undef printNoticeLog
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/zdt.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "app/zaxis.h"
#include "logic/recovery.h"
#include "logic/startup.h"

int runs=0,homes=0,grips=0,parks=0,badGrip=0;
bool interruptGrip=false,interruptPark=false,hardFailGrip=false;
HomeStage homingStage=HomeIdle;
Homing::SeekOutcome gripOutcome=Homing::SeekOutcome::Found;

void notice(const char*){}
void noticef(const char*,...){}
bool calibrated(){return true;}
bool stationary(){return true;}
bool gripperAtWorkingBase(){return true;}
void stopHoming(bool,FaultReason,const char*){homingStage=HomeIdle;}
void stopMotion(){}
void stopZMotion(){}
void cancelHomingRetry(){}
void cancelGripperHome(){}
void requestStripRestore(){}
void updateStatus(){}
bool homingRetryPending(){return false;}
bool parkMachine(){++parks;if(interruptPark) Startup::stop();return true;}
bool raiseServo(){return true;}
namespace ServoDriver {int16_t pulseUs(){return 1200;}}
namespace Lighting {void endVisionLighting(){}}
namespace Runtime {bool active(){return false;}}
namespace Recovery {void cancel(){}}
namespace Zdt {
GripperFeedback& gripper(){static GripperFeedback feedback;return feedback;}
}
namespace Homing {
bool startXY(){++homes;homingStage=HomeWaitFeedback;return true;}
bool startGripper(Source,bool,int32_t){
  ++grips;
  if(interruptGrip) Startup::stop();
  if(hardFailGrip) {gripOutcome=SeekOutcome::DriverFailed;return false;}
  gripOutcome=SeekOutcome::Found;
  return grips>badGrip;
}
SeekOutcome lastGripperSeekOutcome(){return gripOutcome;}
void resetGripperBootRetry(){}
bool active(){return homingStage!=HomeIdle;}
void service(){}
void stop(){homingStage=HomeIdle;}
bool completed(){return true;}
bool failed(){return false;}
Stage stage(){return Stage::Idle;}
HomeStage xyStage(){return homingStage;}
uint32_t homeStep(){return 0;}
}
const Motion& gantryMotion(){static Motion m;return m;}
bool gantryFault(){return false;}
bool gripHolding(){return false;}
bool gripMotionRunning(){return false;}
bool gripGestureRunning(){return false;}
uint8_t gripBootStep(){return 0;}

#include "logic/startup.cpp"
#include "drivers/display.cpp"
#include "app/real_ui.cpp"

void settle() {
  for(int n=0;n<18;++n) {
    now+=500;
    RealUI::service();
    Startup::service();
    homingStage=HomeIdle;
  }
}
void reset(bool autohome=true,bool autorun=true) {
  runs=homes=grips=parks=badGrip=0;
  interruptGrip=interruptPark=hardFailGrip=false;
  gripOutcome=Homing::SeekOutcome::Found;
  C::autoHomingOnBoot=autohome;
  C::autoOmegaAfterHome=autorun;
  Startup::begin();
}
void sendKey(uint8_t key,bool corrupt=false) {
  uint8_t data[]={0x5a,0xa5,7,0x41,0xff,0xff,0,key,0,0};
  const auto sum=Display::crc16(data+3,5);
  data[8]=uint8_t(sum)^corrupt;data[9]=sum>>8;
  for(auto c:data) Display::acceptByte(c);
  RealUI::service();
}
int main() {
  RealUI::setStopHandler([](){Startup::stop();});
  Startup::setCompetitionHandlers(nullptr,[](){++runs;});
  for(bool h:{true,false}) for(bool a:{true,false}) {
    reset(h,a);
    now+=1999;Startup::service();assert(!homes);
    if(!h){settle();assert(!homes&&!grips&&!parks&&!runs);Startup::home();}
    settle();
    assert(homes==1&&grips==1&&parks==1&&runs==int(a));
    Startup::home();settle();
    assert(homes==2&&runs==int(a));
  }
  reset();sendKey(12);sendKey(13,true);assert(!Startup::stopped());
  sendKey(13);settle();assert(!homes&&!runs&&Startup::stopped());
  Startup::home();settle();assert(homes==1&&parks==1&&!runs);
  reset();now+=2000;Startup::service();assert(homingStage);
  sendKey(13);assert(!homingStage);settle();assert(!runs&&!grips&&!parks);
  reset();interruptGrip=true;settle();assert(Startup::stopped()&&!parks&&!runs);
  reset();interruptPark=true;settle();assert(Startup::stopped()&&!runs);
  reset();badGrip=2;settle();assert(grips==3&&runs==1);
  reset();badGrip=5;settle();assert(grips==3&&!runs&&!parks);
  // 驱动明确失败（0x3B 失败位）：不盲目重试，一次即转 MANUAL。
  reset();hardFailGrip=true;settle();
  assert(grips==1&&!runs&&!parks&&!Startup::ready());
}
