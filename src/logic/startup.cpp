#include "config.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/zaxis.h"
#include "common/logger.h"
#include "drivers/servo.h"
#include "drivers/zdt.h"
#include "logic/recovery.h"
#include "logic/startup.h"
#include "stm32h7xx_hal.h"

namespace Startup {
namespace {
enum class Step : uint8_t { Manual, Wait, XY, Grip, Park, Ready, Stopped };
Step step=Step::Manual;
uint32_t due=0;
bool autoRun=false;
uint8_t retries=0;
Startup::Action stopCompetition=nullptr;
Startup::Action autoStart=nullptr;
const char* resetCauseText="unknown";

void fail(const char *reason) {
  step=Step::Manual;
  autoRun=false;
  Homing::resetGripperBootRetry();   // Startup 周期结束：清空软阈值重试上下文
  noticef("INIT failed=%s; rebooting",reason);
  requestStripRestore();
  // 开机初始化在重试流程用尽后仍失败：软复位 MCU，重新走开机回零，
  // 不留在 MANUAL 等人工 home（操作者要求：失败就再次 reboot）。
#if defined(ARDUINO)
  if constexpr(C::hostFeedback) Serial.flush();
#endif
  delay(50);
  NVIC_SystemReset();
}
}

void setCompetitionHandlers(Action stopCompetitionHandler,Action autoStartHandler) {
  stopCompetition=stopCompetitionHandler;
  autoStart=autoStartHandler;
}

const char* name() {
  constexpr const char* names[]={"MANUAL","WAIT","XY","GRIP","PARK","READY","STOPPED"};
  return names[uint8_t(step)];
}

void setResetCause(const char* text) {resetCauseText=text;}
const char* resetCause() {return resetCauseText;}

bool busy() {return step>=Step::Wait && step<=Step::Park;}
bool ready() {return step==Step::Ready;}
bool stopped() {return step==Step::Stopped;}

void begin() {
  autoRun=C::autoOmegaAfterHome;
  Homing::resetGripperBootRetry();
  step=C::autoHomingOnBoot?Step::Wait:Step::Manual;
  due=millis()+C::bootHomingDelayMs;
  noticef("INIT %s auto_home=%u auto_omega=%u",name(),unsigned(C::autoHomingOnBoot),unsigned(autoRun));
  if(step==Step::Manual) requestStripRestore();
}

void home() {
  if(Runtime::active() || busy() || gantryMotion().running || gantryMotion().stopping ||
     gripHolding() || gripMotionRunning() || gripGestureRunning() || Homing::xyStage()!=HomeIdle ||
     ServoDriver::pulseUs()>C::servoUpLimitUs) {
    motionLog().println("ERR home requires idle axes, empty grip and raised Z");
    return;
  }
  retries=0;
  Homing::resetGripperBootRetry();
  due=millis();
  step=Step::Wait;
  notice("INIT home");
}

void stop() {
  if(stopped()) {stopZMotion();return;}
  autoRun=false;
  step=Step::Stopped;
  cancelHomingRetry();
  Recovery::cancel();
  stopZMotion();
  cancelGripperHome();
  Homing::resetGripperBootRetry();
  if(Runtime::active() && stopCompetition) stopCompetition();
  else if(Homing::xyStage()!=HomeIdle) stopHoming(false,NoFault,"operator stop");
  else stopMotion();
  Lighting::endVisionLighting();
  notice("STOP latched; inspect then home");
}

void service() {
  if(!busy() || int32_t(millis()-due)<0) return;
  switch(step) {
    case Step::Wait:
      if(gripBootStep()) return;
      if(!Homing::startXY()) {fail("xy_start");return;}
      step=Step::XY;
      return;
    case Step::XY:
      if(Homing::xyStage()!=HomeIdle || homingRetryPending()) return;
      if(!calibrated() || gantryFault() || !stationary()) {fail("xy");return;}
      step=Step::Grip;
      retries=0;
      return;
    case Step::Grip: {
      if(gantryFault() || !calibrated()) {fail("xy_lost");return;}
      const bool ok=Homing::startGripper(Homing::Source::Boot);
      if(stopped()) return;
      if(!ok) {
        // 先分原因再重试：驱动明确失败/未退出回零/保护置位不盲目重试。
        const Homing::SeekOutcome outcome=Homing::lastGripperSeekOutcome();
        const bool hard=outcome==Homing::SeekOutcome::DriverFailed ||
                        outcome==Homing::SeekOutcome::StillHoming ||
                        (Zdt::gripper().homeFlags&0x30)!=0;
        if(++retries>=3 || hard) {fail("grip");return;}
        due=millis()+C::gripBootRetryMs;
        noticef("INIT grip retry=%u why=%s",unsigned(retries),
                Homing::seekOutcomeText(outcome));
        return;
      }
      step=Step::Park;
      due=millis()+300;
      return;
    }
    case Step::Park: {
      const bool ok=gripperAtWorkingBase() && parkMachine();
      if(stopped()) return;
      if(!ok || !stationary() || !gripperAtWorkingBase()) {fail("park");return;}
      // 到待机点 (150,5) 之后再升到最高点；之后的作业运动保持最高点
      if(ServoDriver::pulseUs()!=C::servoStartUs) {
        const bool up=raiseServo();
        if(stopped()) return;
        if(!up) {fail("z_lift");return;}
      }
      step=Step::Ready;
      Homing::resetGripperBootRetry();
      requestStripRestore();
      notice("INIT READY");
      // 每次上电只允许一次自动启动。
      if(autoRun) {
        autoRun=false;
        if(autoStart) autoStart();
      }
      return;
    }
    default: return;
  }
}
}
