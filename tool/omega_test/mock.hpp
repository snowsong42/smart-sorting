#pragma once
// Host-only hardware substitution. Distances in tenths of a millimetre.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>
using std::min;
using std::max;
using pin_size_t=int;
#include "config.h"

struct Uart {
  Uart(){}
  Uart(int,int){}
  int available(){return 0;}
  int read(){return 0;}
  void begin(int){}
  void flush(){}
  void write(const uint8_t*,unsigned){}
  int availableForWrite(){return 64;}
};
// 真实格式化的 Print（供上位机反馈测试捕获输出；simulation 的被测代码
// 在比赛版下 motionLog 走 nullLog，不进 Serial，行为不受影响）。
struct Print {
  virtual size_t write(uint8_t)=0;
  virtual size_t write(const uint8_t*,size_t)=0;
  virtual ~Print()=default;
  size_t print(const char* s) {return write(reinterpret_cast<const uint8_t*>(s),strlen(s));}
  size_t print(char c) {return write(uint8_t(c));}
  size_t print(int v) {char b[16];std::snprintf(b,sizeof b,"%d",v);return print(b);}
  size_t print(unsigned v) {char b[16];std::snprintf(b,sizeof b,"%u",v);return print(b);}
  size_t print(long v) {char b[24];std::snprintf(b,sizeof b,"%ld",v);return print(b);}
  size_t print(unsigned long v) {char b[24];std::snprintf(b,sizeof b,"%lu",v);return print(b);}
  size_t print(double v,int digits=2) {char b[40];std::snprintf(b,sizeof b,"%.*f",digits,v);return print(b);}
  size_t println() {return write(reinterpret_cast<const uint8_t*>("\r\n"),2);}
  template<class T> size_t println(T v) {const size_t n=print(v);return n+println();}
  virtual int availableForWrite() {return 64;}
};
// 可注入输入、捕获输出的 USB CDC 模拟（writable 置零模拟拥塞）。
struct TestSerial : Print {
  std::string rx; size_t rxPos=0;
  std::string tx; int writable=127;
  size_t maxWrite=127;  // 可写空间充足时，仍可注入实际短写或零写
  int available() {return int(rx.size()-rxPos);}
  int read() {return rxPos<rx.size()?int(uint8_t(rx[rxPos++])):-1;}
  int availableForWrite() override {return writable;}
  void begin(int) {}
  void flush() {}
  void end() {writable=0;}
  size_t write(uint8_t c) override {return write(&c,1);}
  size_t write(const uint8_t* d,size_t n) override {
    if(writable<=0) return 0;
    const size_t accepted=min(n,min(size_t(writable),maxWrite));
    tx.append(reinterpret_cast<const char*>(d),accepted);
    return accepted;
  }
} Serial;
// 宿主端用函数 mock：解除 logger.h 的宏，让被测代码调用下面的空实现。
// motionLog 由 logger.h 的 inline 版本接管（比赛版返回 nullLog）。
// printNoticeLog 转发真实回放：调试版（含 logger.cpp 的测试）走 Impl，
// 比赛版的调用在编译期丢弃，simulation 无需链接 Impl。
#include "common/logger.h"
#undef notice
#undef noticef
#undef printNoticeLog
inline void printNoticeLog() {
  if constexpr(C::hostFeedback) printNoticeLogImpl();
}

enum {PC0,PC1,PC4,PD14,PB8,PB9,PB10,PB11,PD5,PD6,PD8,PD9,PD0,PD1,
      PE9,PA1,PA9,PA10,PA9_ALT1,PA10_ALT1,OUTPUT,HIGH,LOW=0,
      INPUT_PULLUP,INPUT_PULLDOWN,HEX};
uint32_t tick=100;
uint32_t millis(){return tick;}
// micros 每次调用前进 500µs：BoundedCdc 拥塞测试需要时钟推进（simulation 不调它）。
uint32_t microsCalls=0;
uint32_t micros(){return tick*1000+(microsCalls++)*500;}
void delay(unsigned ms){tick+=ms;}
void delayMicroseconds(unsigned){}
void noInterrupts(){}
void interrupts(){}
void pinMode(int,int){}
void digitalWrite(int,int){}
// 高密度诊断：直接编译真实实现（比赛版全空，两模式行为正确）。
#include "common/diag.cpp"
struct I2C_TypeDef {uint32_t CR1=1,OAR1=0x8000;} port1,port2;
auto I2C1=&port1,I2C2=&port2;
struct Port {uint32_t PUPDR=0,IDR=0;} port;
auto GPIOB=&port;
struct TwoWire {
  TwoWire(int,int){}
  void begin(int,bool,bool){}
  void onRequest(void(*)()){}
  void onReceive(void(*)(int)){}
  void write(uint8_t*,int){}
  int available(){return 0;}
  int read(){return 0;}
};
struct Servo {
  int pulse=1150;
  void attach(int,int){}
  void writeMicroseconds(int v){pulse=v;}
  int readMicroseconds(){return pulse;}
};
#include "common/logger.h"
#include "drivers/camera.h"
#include "drivers/display.h"
#include "drivers/led.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"
#include "app/gantry.h"
#include "app/geometry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "app/vision.h"
#include "app/zaxis.h"
#include "logic/console.h"
#include "logic/recovery.h"
#include "logic/startup.h"

namespace Competition {void stop();}

namespace {
Motion mockMotion;
Calibration mockCalibration{C::defaultXMaxTenths,C::defaultYMaxTenths};
bool mockFault=false;
FaultReason mockFaultReason=NoFault;
Status mockStatus=Ready;
bool mockXZeroValid=true,mockYZeroValid=true;
int64_t mockXZero2=0,mockYZero2=0;
uint16_t mockXyCurrentOverride=0;

bool mockGripBaseKnown=true;
bool mockGripHolding=false;
// 模拟“夹爪持物时工件压着 PC1 探针”（模型贴近现场：持物时该探针一直为低）。
int digitalRead(int pin){return (pin==PC1 && mockGripHolding)?LOW:1;}
int32_t mockGripSentNet=0;
uint32_t mockGripperReadyMs=0;
int32_t mockGripperBaseRaw=0;
int32_t mockGripMinPulses=C::gripClosedNetPulses;
int32_t mockGripMaxPulses=C::gripOpenNetPulses;
uint16_t mockGripCurrentOverride=0,mockGripHoldOverride=0,mockGripCurrentSet=0;
bool mockGripGestureRunning=false;
uint8_t mockGripBootStep=0;
bool mockGripperZeroValid=true;
bool mockGripMotionRunning=false;
HomeStage mockHomeStage=HomeIdle;
Axis mockAxes[2]={{nullptr,0},{nullptr,1}};
GripperFeedback mockGripper=[](){GripperFeedback g;g.flags=3;return g;}();

int overshoot=0;
uint32_t staleUntil=0;
bool staleRelease=false,stopRecheck=false,overshootPick=false;
int32_t x=C::parkXTenths,y=C::parkYTenths;
int grabs=0,drops=0,homes=0,pushes=0,box=0;
bool mockStageOccupied=false;
bool failOpen=false,recoverOpen=false,interruptDrop=false;

Runtime::Query qActive=nullptr,qAborted=nullptr,qStopped=nullptr,qBusy=nullptr,qRecovery=nullptr;
Runtime::TravelTargetSetter qTravel=nullptr;
}

const Motion& gantryMotion() {return mockMotion;}
const Calibration& gantryCalibration() {return mockCalibration;}
bool gantryFault() {return mockFault;}
FaultReason gantryFaultReason() {return mockFaultReason;}
Status gantryStatus() {return mockStatus;}
void gantrySetFault(FaultReason reason) {mockFault=true;mockFaultReason=reason;mockStatus=Error;}
void gantryClearFault() {mockFault=false;mockFaultReason=NoFault;}
void gantrySetStatus(Status value) {mockStatus=value;}
void gantrySetLimits(int32_t xMax,int32_t yMax) {mockCalibration.xMax=xMax;mockCalibration.yMax=yMax;}
void gantryInvalidateZeros() {mockXZeroValid=mockYZeroValid=false;}
void gantrySetXZero(int64_t value) {mockXZero2=value;mockXZeroValid=true;}
void gantrySetYZero(int64_t value) {mockYZero2=value;mockYZeroValid=true;}
bool gantryXZeroValid() {return mockXZeroValid;}
bool gantryYZeroValid() {return mockYZeroValid;}
int64_t gantryXZero2() {return mockXZero2;}
int64_t gantryYZero2() {return mockYZero2;}
uint16_t gantryXyCurrentOverride() {return mockXyCurrentOverride;}
void gantrySetXyCurrentOverride(uint16_t value) {mockXyCurrentOverride=value;}

bool gripBaseKnown() {return mockGripBaseKnown;}
bool gripHolding() {return mockGripHolding;}
int32_t gripperSentNet() {return mockGripSentNet;}
uint32_t gripperReadyMs() {return mockGripperReadyMs;}
int32_t gripperBaseRaw() {return mockGripperBaseRaw;}
int32_t gripMinPulses() {return mockGripMinPulses;}
int32_t gripMaxPulses() {return mockGripMaxPulses;}
uint16_t gripCurrentOverrideMa() {return mockGripCurrentOverride;}
uint16_t gripHoldOverrideMa() {return mockGripHoldOverride;}
uint16_t gripCurrentSetMa() {return mockGripCurrentSet;}
bool gripGestureRunning() {return mockGripGestureRunning;}
uint8_t gripBootStep() {return mockGripBootStep;}
bool gripperZeroValid() {return mockGripperZeroValid;}
bool gripMotionRunning() {return mockGripMotionRunning;}
void setGripBaseKnown(bool value) {mockGripBaseKnown=value;}
void setGripHolding(bool value) {mockGripHolding=value;}
void setGripperSentNet(int32_t value) {mockGripSentNet=value;}
void setGripperReadyMs(uint32_t value) {mockGripperReadyMs=value;}
void setGripperBaseRaw(int32_t value) {mockGripperBaseRaw=value;}
void setGripMinPulses(int32_t value) {mockGripMinPulses=value;}
void setGripMaxPulses(int32_t value) {mockGripMaxPulses=value;}
void setGripCurrentOverrideMa(uint16_t value) {mockGripCurrentOverride=value;}
void setGripHoldOverrideMa(uint16_t value) {mockGripHoldOverride=value;}
void setGripCurrentSetMa(uint16_t value) {mockGripCurrentSet=value;}
void setGripGestureRunning(bool value) {mockGripGestureRunning=value;}
void setGripperZeroValid(bool value) {mockGripperZeroValid=value;}

namespace Runtime {
void setQueries(Query competitionActive,Query competitionAborted,
                Query startupStopped,Query startupBusy) {
  qActive=competitionActive;qAborted=competitionAborted;
  qStopped=startupStopped;qBusy=startupBusy;
}
void setRecoveryQuery(Query query) {qRecovery=query;}
void setTravelTargetSetter(TravelTargetSetter setter) {qTravel=setter;}
bool active() {return qActive && qActive();}
bool aborted() {return qAborted && qAborted();}
bool stopped() {return qStopped && qStopped();}
bool busy() {return qBusy && qBusy();}
bool recoveryPending() {return qRecovery && qRecovery();}
void setTravelTarget(int32_t tx,int32_t ty) {if(qTravel) qTravel(tx,ty);}
}

namespace Zdt {
Axis (&axes())[2] {return mockAxes;}
Axis& axis(uint8_t i) {return mockAxes[i];}
GripperFeedback& gripper() {return mockGripper;}
void begin(){}
void serviceAxis(Axis& a){a.enabled=true;a.positionMs=a.speedMs=a.statusMs=tick;}
void serviceGripperRx(){
  mockGripper.speedMs=tick;
  if((!staleRelease || drops==0) && tick>=staleUntil) mockGripper.flagsMs=tick;
  if(stopRecheck && drops==1) {stopRecheck=false;Competition::stop();}
}
void queryGripper(uint8_t){}
void requestClearAxes(){}
bool ensureCrc8(){return true;}
}

namespace Homing {
HomeStage xyStage() {return mockHomeStage;}
bool xyActive() {return mockHomeStage!=HomeIdle;}
bool active() {return mockHomeStage!=HomeIdle;}
bool completed() {return false;}
bool failed() {return false;}
Stage stage() {return Stage::Idle;}
uint32_t homeStep() {return 0;}
void service(){}
void stop(){mockHomeStage=HomeIdle;}
bool start(){mockHomeStage=HomeWaitFeedback;return true;}
bool startXY(){mockHomeStage=HomeWaitFeedback;return true;}
bool startGripper(Source,bool,int32_t){return true;}
SeekOutcome lastGripperSeekOutcome(){return SeekOutcome::Found;}
void resetGripperBootRetry(){}
}

void stopHoming(bool,FaultReason,const char*){mockHomeStage=HomeIdle;}
bool homingRetryPending(){return false;}
void cancelHomingRetry(){}
void requestHoming(){assert(false && "unexpected homing");}
bool homeGripperAfterDrop(){
  assert(!mockGripHolding && ServoDriver::pulseUs()==C::servoStartUs);
  ++homes;mockGripSentNet=0;return true;
}
bool homeGripperAtBoot(){assert(false && "unexpected boot homing");return false;}
bool homeGripper(bool,int32_t){assert(false && "unexpected gripper homing");return false;}
bool gripHomeInProgress(){return false;}
void cancelGripperHome(){}
bool gripActionAborted(){return Runtime::aborted();}
bool gripperAtWorkingBase(){return !mockGripHolding && mockGripSentNet==0;}
int32_t inspectionOpeningPulses(){return mockGripMaxPulses+C::stagePickOpenExtraPulses;}
bool gripPreOpenToMax(){
  assert(ServoDriver::pulseUs()==C::zPreOpenUs || ServoDriver::pulseUs()==C::zEdgePreOpenUs);
  mockGripSentNet=mockGripMaxPulses;return true;
}
bool gripCloseUntilStall(){
  const bool stagePick=ServoDriver::pulseUs()==C::stagePickMaxUs;
  if(stagePick) {
    assert(x==C::stageXTenths && y==C::stageYTenths);
    assert(mockGripSentNet==inspectionOpeningPulses()+(overshootPick?68:0) ||
           mockGripSentNet==inspectionOpeningPulses()+overshoot);
    mockStageOccupied=false;
  } else {
    assert(ServoDriver::pulseUs()==C::zProbeMaxUs && mockGripSentNet==mockGripMaxPulses);
  }
  ++grabs;
  mockGripHolding=true;mockGripSentNet=C::gripClosedNetPulses;return true;
}
bool gripNetSane(){return true;}
bool syncGripNet(){return true;}
void releaseGripHold(){mockGripHolding=false;}
void gripRecoverDrive(){}
void stopGripper(){}
bool gripGoto(int32_t target,bool extra){
  if(extra){
    assert(!mockGripHolding && target==inspectionOpeningPulses());
    mockGripSentNet=target+(overshootPick?68:0);return !overshootPick;
  }
  assert(target==mockGripMaxPulses);
  const bool stageDrop=x==C::stageXTenths && y==C::stageYTenths;
  if(stageDrop){
    assert(x==C::stageXTenths && y==C::stageYTenths);
    if(failOpen){
      assert(ServoDriver::pulseUs()==(homes?C::servoStartUs:C::stageReleaseUs));
      mockGripHolding=false;
      if(!recoverOpen || !homes){mockGripSentNet=696;return false;}
    }else assert(mockGripHolding && ServoDriver::pulseUs()==C::stageReleaseUs);
    mockStageOccupied=true;
  }else{
    assert(mockGripHolding && ServoDriver::pulseUs()==C::servoStartUs);
    box=0;
    for(uint8_t i=0;i<C::omegaBoxCount;++i)
      if(x==C::omegaRoutes[i].xTenths && y==C::omegaRoutes[i].yTenths){box=i+1;break;}
    assert(box);
  }
  if(staleRelease && staleUntil==1){staleRelease=false;staleUntil=tick+2500;}
  ++drops;mockGripHolding=false;mockGripSentNet=target+overshoot;
  return !overshoot;
}
bool moveGripToRaw(int32_t,uint16_t speed,bool,bool retract){
  assert(retract && speed==C::gripRetractSpeedRpm && ServoDriver::pulseUs()==C::servoStartUs);
  assert(x==C::stageViewXTenths && y==C::stageYTenths);
  mockGripSentNet=0;return true;
}
namespace Recovery {
bool pending(){return false;}
bool request(){assert(false && "unexpected recovery");return false;}
void cancel(){}
uint32_t startedAtMs(){return 0;}
void service(){assert(false && "unexpected recovery service");}
Action plan(bool holding,uint8_t recoverStreak){
  return (holding || recoverStreak>=kRecoverLimit) ? Action::Abort : Action::Retry;
}
}

// 动作计数器：host_feedback_test 用它断言两版命令派发一致（simulation 不读）。
int startupHomeCalls=0,startupStopCalls=0;
namespace Startup {
void setCompetitionHandlers(Action,Action){}
void begin(){}
void service(){}
void home(){++startupHomeCalls;}
void stop(){++startupStopCalls;}
bool busy(){return false;}
bool ready(){return true;}
bool stopped(){return false;}
const char* name(){return "READY";}
void setResetCause(const char*){}
const char* resetCause(){return "unknown";}
}

namespace RealUI {
void begin(){}
void serviceInput(){}
void service(){}
void refresh(){}
void setCellProvider(CellProvider){}
void setStopHandler(StopHandler){}
}

namespace Display {
void begin(){}
void service(){
  if(interruptDrop && mockGripHolding && ServoDriver::pulseUs()>=C::stageReleaseUs &&
     x==C::stageXTenths && y==C::stageYTenths){
    interruptDrop=false;Competition::stop();
  }
}
void writeWord(uint16_t,uint16_t){}
void setBrightness(uint8_t){}
bool writable(){return true;}
bool readKey(uint16_t&){return false;}
void acceptByte(uint8_t){}
uint32_t rxBytes(){return 0;}
uint32_t goodFrames(){return 0;}
uint32_t touchBadCrc(){return 0;}
}

// 上位机反馈回放测试（host_feedback_test.cpp）编译真实 usb.cpp/console.cpp，
// 跳过这批与之冲突的空 mock。
#ifndef HOST_FEEDBACK_REAL_CONSOLE
namespace Usb {
void begin(){}
void service(){}
void setLineHandler(LineHandler){}
void enterRomDfu(){}
}
#endif

namespace Lighting {
void begin(){}
void setBrightness(uint8_t){}
void setSuspended(bool){}
void trayLight(){}
void setCam2Light(bool){}
void endVisionLighting(){}
void setMeter(uint16_t,uint16_t,uint8_t,bool){}
void requestRestore(){}
void cancelRestore(){}
void serviceDeferred(){}
}
void requestStripRestore(){}
void cancelStripRestore(){}
void serviceDeferred(){}

#ifndef HOST_FEEDBACK_REAL_CONSOLE
void setCompetitionHandlers(CompetitionCommandHandler,CompetitionStatusHandler,
                            CompetitionTravelHandler){}
void usbCommand(const char*){}
uint32_t watchInterval(){return 0;}
void serviceCameraProbe(){}
void printStatus(){}
void reportConfig(){}
bool machineBusy(){return false;}
#endif

void serviceUi(){}
void serviceGripperMotion(){}
void serviceQueries(){}
void serviceMotion(){}
void refreshUi(){}
void updateStatus(){}
void notice(const char*){}
void noticef(const char*,...){}
void tenthsText(char* s,size_t,int32_t){*s=0;}
int32_t toSteps(int16_t t){return t;}
int16_t toTenths(int32_t s){return s;}
int32_t xSteps(){return x;}
int32_t ySteps(){return y;}
bool readyForXyMove(){return !mockFault && ServoDriver::pulseUs()<=C::servoUpLimitUs;}
bool stationary(){return !mockFault;}
bool calibrated(){return true;}
bool fresh(const Axis&){return true;}
void stopMotion(){}
void failMotion(FaultReason reason){gantrySetFault(reason);}
int32_t motorPos(const Axis& a){return a.index?y:x;}
bool moveCartesian(int32_t a,int32_t b){
  assert(ServoDriver::pulseUs()<=C::servoUpLimitUs && !Runtime::aborted());
  x=a;y=b;return true;
}
bool startBox5PushMove(int32_t targetX){
  assert(Runtime::active() && !Runtime::aborted() && !Runtime::stopped());
  assert(ServoDriver::pulseUs()==C::box5PushUs);
  assert(mockGripBaseKnown && !mockGripHolding && mockGripSentNet==0);
  assert(x==C::box5PushStartXTenths && y==C::box5PushYTenths);
  assert(targetX==C::box5PushEndXTenths);
  x=targetX;box=5;mockStageOccupied=false;++pushes;return true;
}
void registerDriverHandlers(){}
void registerGripperDriverHandlers(){}
void requestGripperBoot(){}
void serviceGripperBoot(){}
