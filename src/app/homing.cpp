#include "config.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/grip_seek.h"
#include "app/homing.h"
#include "common/diag.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "common/logger.h"
#include "common/math_utils.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"

namespace {
struct HomingState {
  HomeStage stage=HomeIdle;
  uint8_t axis=0,queryMotor=0,queryKind=0;
  uint32_t startedMs=0,stageMs=0,seekMs=0,stopMs=0,lastStopMs=0,
           nextQueryMs=0;
  uint32_t sampleAtMs=0;
  bool seenRunning[2]={false,false},stopSent=false,syncFallback=false,
       stallSeen[2]={false,false},currentLimited=false;
  uint8_t contactMotor=0;
  uint32_t peerMs=0;
  int64_t zeroRaw0=0,zeroRaw1=0;
  uint32_t zeroSampleMs=0;
  bool zeroSampleValid=false;
  uint32_t currentAtMs=0,lastStartMs=0;
  uint8_t startAttempts=0,configRetries=0;
};

struct HomeCycle {
  uint32_t startMs=0,xSeekMs=0,pauseMs=0,ySeekMs=0,totalMs=0;
  uint16_t peakMa[2][2]={{0,0},{0,0}};
  uint8_t postFlags[2][2]={{0xFF,0xFF},{0xFF,0xFF}};
  uint8_t first[2]={0xFF,0xFF};
  bool fast[2]={false,false};
};

HomingState homingState;
HomeCycle lastCycleState;
uint32_t homeStepState=0;
constexpr uint32_t kContactSettleTimeoutMs=4000;
constexpr uint32_t kHomeRetryWindowMs=5000;
bool homeRetryUsed=false,homeRetryPending=false;
uint32_t homeRetrySince=0;
bool fullAfterXy=false;
bool operationCompleted=false,operationFailed=false,operationStopped=false;

// X 回零时两轴方向均为真；Y 回零时 M1 反向、M2 同向。
void sendHomeConfigFor(uint8_t motor) {
  Zdt::sendHomeConfig(motor,uint8_t(homingState.axis==0 || motor==1),C::homingSpeedRpm,
                      C::homingDetectSpeedRpm,C::homingDetectCurrentMa,
                      C::homingDetectMs,C::homingDriverTimeoutMs);
  homingState.stageMs=millis();
}
}

bool homingRetryPending() {return homeRetryPending;}
void cancelHomingRetry() {homeRetryPending=false;}

uint16_t normalMaNow() {
  return gantryXyCurrentOverride()?gantryXyCurrentOverride():C::normalCurrentMa;
}

void stopHoming(bool failed,FaultReason reason,const char* why) {
  const bool retryable=failed && !homeRetryUsed &&
    (homingState.stage==HomeReadPosition || (homingState.axis==1 && reason==HomeRejected));
  Zdt::interruptAxes(false);
  delay(3);
  Zdt::stopAxes(false);
  homingState.stage=HomeIdle;
  gantryInvalidateZeros();
  if(C::homingCurrentLimitEnabled) Zdt::sendClosedLoopCurrent(normalMaNow());
  requestStripRestore();
  if(failed) gantrySetFault(reason);
  else gantrySetStatus(Stopped);
  refreshUi();
  noticef("%s %s",failed?"HOME_FAULT":"HOME_STOPPED",why);
  fullAfterXy=false;
  operationFailed=failed;
  operationCompleted=false;
  operationStopped=!failed;
  homeRetryPending=retryable;
  if(homeRetryPending) {
    homeRetrySince=millis();
    notice("HOME_RETRY waiting for fresh stationary feedback");
  }
}

static bool beginHoming() {
  if(homingState.stage!=HomeIdle || gantryMotion().running || gantryMotion().stopping ||
     gripMotionRunning() || (gantryFault() && gantryFaultReason()==LostFeedback && !feedbackReady()) ||
     ServoDriver::pulseUs()>C::servoUpLimitUs) {
    notice("ERR home requires idle XY, raised Z and fresh feedback after link loss");return false;
  }
  gantryClearFault();
  homingState=HomingState{};
  lastCycleState=HomeCycle{};
  lastCycleState.startMs=millis();
  {
    Zdt::interruptAxes();
    delay(3);
    Zdt::stopAxes(true);
    for(Axis& a:Zdt::axes()) {a.homeStartAck=0xFF;a.homeFlagsMs=0;a.stall=false;}
  }
  cancelStripRestore();
  Lighting::setSuspended(true);
  if(C::homeScreenDim) Display::setBrightness(C::screenBrightnessHoming);
  homingState.stage=HomeWaitFeedback;
  homingState.startedMs=millis();
  gantryInvalidateZeros();
  gantrySetStatus(Moving);refreshUi();
  ServoDriver::writeAndRead(C::homingZUs);   // 回零过程 Z 下移到最高点+100，防机构干涉寻边
  {
    const int32_t mm10=C::defaultXMaxTenths;
    noticef("HOME_WAIT display X=%ld.%ldmm then Y=0",long(mm10/10),long(mm10%10));
  }
  return true;
}

void requestHoming() {
  if(beginHoming()) {
    cancelHomingRetry();
    homeRetryUsed=false;
  }
}

static void serviceHomingRetry(uint32_t now) {
  if(!homeRetryPending) return;
  if(now-homeRetrySince>=kHomeRetryWindowMs) {
    cancelHomingRetry();
    notice("HOME_RETRY skipped; machine not ready");
    return;
  }
  if(Runtime::active() || gantryMotion().running || gantryMotion().stopping || gripMotionRunning() ||
     gripGestureRunning() || gripHolding() || ServoDriver::pulseUs()>C::servoUpLimitUs) return;
  if(gripBaseKnown() && !gripperAtWorkingBase()) return;
  for(const Axis& a:Zdt::axes()) {
    if(!fresh(a) || !a.enabled || a.stall || a.speedNowRpm!=0 || a.positionCandidatePending ||
       int32_t(a.positionMs-homeRetrySince)<=0 || int32_t(a.statusMs-homeRetrySince)<=0 ||
       int32_t(a.speedMs-homeRetrySince)<=0) return;
  }
  cancelHomingRetry();
  homeRetryUsed=true;
  notice("HOME_RETRY starting one new X then Y cycle");
  beginHoming();
}

void setHomeStep(uint32_t step) {homeStepState=step;}
HomeStage Homing::xyStage() {return homingState.stage;}
bool Homing::xyActive() {return homingState.stage!=HomeIdle;}
uint32_t Homing::homeStep() {return homeStepState;}

void finishHomingSave() {
  homingState.stage=HomeIdle;
  homeStepState=C::homeStepDone;
  updateStatus();refreshUi();
  char xb[12],yb[12];
  tenthsText(xb,sizeof(xb),xSteps());
  tenthsText(yb,sizeof(yb),ySteps());
  noticef("HOME_DONE display X=%smm Y=%smm total_ms=%lu seekX=%lu seekY=%lu",
          xb,yb,static_cast<unsigned long>(lastCycleState.totalMs),
          static_cast<unsigned long>(lastCycleState.xSeekMs),
          static_cast<unsigned long>(lastCycleState.ySeekMs));
  if(fullAfterXy) {
    fullAfterXy=false;
    const bool ok=homeGripperAtBoot();
    operationCompleted=ok;
    operationFailed=!ok;
    operationStopped=false;
  } else {
    operationCompleted=true;
    operationFailed=false;
    operationStopped=false;
  }
}

void finishHomingRest() {
  lastCycleState.totalMs=millis()-lastCycleState.startMs;
  Zdt::clearLatchedStall("after homing");
  if(C::homingCurrentLimitEnabled) Zdt::sendClosedLoopCurrent(normalMaNow());
  requestStripRestore();
}

void contactStop(uint32_t now,uint8_t motor,const char* reason) {
  const uint32_t seekMs=now-homingState.seekMs;
  if(homingState.axis==0) lastCycleState.xSeekMs=seekMs; else lastCycleState.ySeekMs=seekMs;
  lastCycleState.first[homingState.axis]=motor;
  homingState.stage=HomeWaitPeer;homingState.peerMs=now;homingState.contactMotor=motor;
  homingState.nextQueryMs=now+30;
  homingState.sampleAtMs=now+150;
  noticef("HOME_CONTACT %c first=M%u why=%s seek_ms=%lu peak_mA=M1:%u M2:%u",
          homingState.axis==0?'X':'Y',unsigned(motor+1),reason,
          static_cast<unsigned long>(seekMs),
          unsigned(lastCycleState.peakMa[homingState.axis][0]),
          unsigned(lastCycleState.peakMa[homingState.axis][1]));
}

void serviceHomePeerWait(uint32_t now) {
  if(int32_t(now-homingState.nextQueryMs)>=0) {
    Zdt::sendQuery(0,0x3B);
    Zdt::sendQuery(1,0x3B);
    homingState.nextQueryMs=now+30;
    return;
  }
  const uint8_t peer=uint8_t(1-homingState.contactMotor);
  if(now-homingState.peerMs>C::homingPeerWaitMs) {
    Zdt::interruptAxes();
    notice("HOME_PEER_ABORT 0x9C");
  } else if(Zdt::axes()[peer].homeFlagsMs>homingState.peerMs &&
            !(Zdt::axes()[peer].homeFlags&0x04)) {
    notice("HOME_PEER_CLEAN no interrupt needed");
  } else return;
  homingState.stage=HomeStopping;homingState.stopMs=now;
  homingState.stopSent=false;homingState.queryMotor=0;homingState.queryKind=0;
  homingState.nextQueryMs=now+30;
}

bool applyClosedLoopCurrent(uint16_t milliamps,uint32_t waitMs) {
  Zdt::resetCurrentAck();
  for(uint8_t attempt=0;attempt<3;++attempt) {
    for(uint8_t i=0;i<2;++i) {
      if(Zdt::axes()[i].currentLimitAck==0x02) continue;
      Zdt::sendClosedLoopCurrentTo(i,milliamps);
    }
    const uint32_t start=millis();
    while(millis()-start<waitMs) {
      Display::service();Usb::service();
      if(Runtime::stopped()) return false;
      for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
      if(Zdt::axes()[0].currentLimitAck!=0xFF && Zdt::axes()[1].currentLimitAck!=0xFF) break;
      delay(1);
    }
    if(Zdt::axes()[0].currentLimitAck==0x02 && Zdt::axes()[1].currentLimitAck==0x02) break;
    delay(20);
  }
  const bool ok=Zdt::axes()[0].currentLimitAck==0x02 && Zdt::axes()[1].currentLimitAck==0x02;
  noticef("HOME_CURRENT %umA ack=M1:0x%X M2:0x%X",unsigned(milliamps),
          unsigned(Zdt::axes()[0].currentLimitAck),unsigned(Zdt::axes()[1].currentLimitAck));
  return ok;
}

bool applyRearAngle(uint16_t tenthsDeg,uint32_t waitMs) {
  Zdt::sendRearAngle(tenthsDeg);
  const uint32_t start=millis();
  while(millis()-start<waitMs) {
    Display::service();Usb::service();
    if(Runtime::stopped()) return false;
    for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
    if(Zdt::axes()[0].rearAck!=0xFF && Zdt::axes()[1].rearAck!=0xFF) break;
    delay(1);
  }
  const bool ok=Zdt::axes()[0].rearAck==0x02 && Zdt::axes()[1].rearAck==0x02;
  noticef("HOME_REAR_ANGLE %u (0.1deg) ack=M1:0x%X M2:0x%X",unsigned(tenthsDeg),
          unsigned(Zdt::axes()[0].rearAck),unsigned(Zdt::axes()[1].rearAck));
  return ok;
}

void serviceHoming() {
  const uint32_t now=millis();
  if(homingState.stage==HomeIdle) {serviceHomingRetry(now);return;}
  // 记录本次寻边过程中采样到的相电流峰值（供 HOME_CONTACT 日志）。
  if(homingState.stage!=HomeIdle) {
    for(uint8_t i=0;i<2;++i) {
      const Axis& a=Zdt::axes()[i];
      uint16_t& peak=lastCycleState.peakMa[homingState.axis][i];
      if(a.seekCurrentValid && a.seekCurrentMa>peak) peak=a.seekCurrentMa;
    }
  }
  if(homingState.stage==HomeRestSettle) {
    const uint32_t waited=now-homingState.stageMs;
    const bool fresh=Zdt::axes()[0].positionMs>homingState.stageMs &&
                     Zdt::axes()[1].positionMs>homingState.stageMs;
    const bool moving=gantryMotion().running || gantryMotion().stopping ||
                      Zdt::axes()[0].speedNowRpm!=0 || Zdt::axes()[1].speedNowRpm!=0;
    if(!fresh || moving || waited<C::homingRestSettleMs) {
      if(waited<C::homingRestSettleMs+C::homingRestSettleTimeoutMs) return;
      notice(!fresh?"HOME_REST_TIMEOUT no fresh 0x36; zero kept from the stop":
                    "HOME_REST_TIMEOUT still moving; zero kept from the stop");
      finishHomingSave();
      return;
    }
    const int64_t before=y2()-gantryYZero2();
    const int64_t d0=Zdt::axes()[0].raw-homingState.zeroRaw0;
    const int64_t d1=Zdt::axes()[1].raw-homingState.zeroRaw1;
    gantrySetYZero(y2());
    noticef("HOME_ZERO_REST dY=%ld pulses dM1=%ld dM2=%ld after=%lums",
            long(before),long(d0),long(d1),
            static_cast<unsigned long>(waited));
    finishHomingSave();
    return;
  }
  if(homingState.stage==HomeWaitFeedback) {
    if(now-homingState.startedMs>15000) {
      stopHoming(true,LostFeedback,"drivers not ready in 15 s");return;
    }
    if(C::homingCurrentLimitEnabled && !homingState.currentLimited &&
       feedbackReady() && Zdt::axes()[0].enabled && Zdt::axes()[1].enabled) {
      homingState.currentLimited=true;
      homingState.currentAtMs=millis();
      if(!applyClosedLoopCurrent(C::homingCurrentLimitMa,300)) {
        if(Runtime::stopped()) return;
        notice("HOME_CURRENT_FAILED; continuing at the stored driver value");
      }
      delay(5);
      applyRearAngle(C::homingRearAngleX10,300);
      return;
    }
    if(now-homingState.startedMs<C::homingReadyGateMs || !feedbackReady() ||
       !Zdt::axes()[0].enabled || !Zdt::axes()[1].enabled ||
       Zdt::axes()[0].stall || Zdt::axes()[1].stall ||
       Zdt::axes()[0].speedNowRpm!=0 || Zdt::axes()[1].speedNowRpm!=0 ||
       Zdt::axes()[0].pending || Zdt::axes()[1].pending ||
       now-Zdt::axes()[0].lastByteMs<12 || now-Zdt::axes()[1].lastByteMs<12) return;
    if(homingState.currentAtMs && now-homingState.currentAtMs<C::homingCurrentSettleMs) return;
    setHomeStep(C::homeStepRetreat);
    homingState.stage=HomeConfigureM1;
    sendHomeConfigFor(0);
    notice("HOME_X_CONFIG M1- M2-");return;
  }
  if(homingState.stage==HomeConfigureM1 || homingState.stage==HomeConfigureM2) {
    const uint8_t motor=homingState.stage==HomeConfigureM1?0:1;
    const uint8_t ack=Zdt::axes()[motor].homeConfigAck;
    if(ack==0xFF) {
      if(now-homingState.stageMs>700) {
        if(homingState.configRetries<2) {
          ++homingState.configRetries;
          noticef("HOME_CONFIG_RETRY M%u attempt=%u",
                  unsigned(motor+1),unsigned(homingState.configRetries+1));
          sendHomeConfigFor(motor);
        } else stopHoming(true,HomeRejected,"0x4C config ACK timeout");
      }
      return;
    }
    if(ack!=0x02) {
      stopHoming(true,HomeRejected,"0x4C config rejected");return;
    }
    if(motor==0) {
      homingState.stage=HomeConfigureM2;homingState.configRetries=0;
      sendHomeConfigFor(1);
      return;
    }
    for(Axis& a:Zdt::axes()) {
      a.homeStartAck=0xFF;a.homeFlagsMs=0;
      a.seekCurrentValid=false;a.stall=false;
    }
    homingState.stage=HomeStartM2;homingState.stageMs=now;
    homingState.startAttempts=0;homingState.lastStartMs=0;return;
  }
  if(homingState.stage==HomeStartM2) {
    if(now-homingState.stageMs<60) return;
    if(Zdt::axes()[0].homeStartAck!=0x02 || Zdt::axes()[1].homeStartAck!=0x02) {
      if(homingState.startAttempts && now-homingState.lastStartMs<150) return;
      if(homingState.startAttempts>=4) {
        stopHoming(true,HomeRejected,"0x9A start not acknowledged");return;
      }
      for(uint8_t i=0;i<2;++i) {
        if(Zdt::axes()[i].homeStartAck==0x02) continue;
        if(homingState.startAttempts==0) {
          Zdt::axes()[i].homeStartAck=0xFF;Zdt::axes()[i].homeFlagsMs=0;
          Zdt::axes()[i].seekCurrentValid=false;Zdt::axes()[i].stall=false;
        }
        Zdt::sendHomeStart(i,C::homingSyncStart);
        if(!C::homingSyncStart) delay(12);
      }
      ++homingState.startAttempts;homingState.lastStartMs=now;
      if(homingState.startAttempts==1)
        noticef("HOME_9A_SENT %s trigger",C::homingSyncStart?"cached":"immediate");
      return;
    }
    setHomeStep(homingState.axis==0?C::homeStepXSeek:C::homeStepYSeek);
    if(C::homingSyncStart) Zdt::sendSyncHoming();
    homingState.stage=HomeSeeking;homingState.seekMs=now;
    homingState.nextQueryMs=now+100;
    homingState.sampleAtMs=now+600;
    homingState.queryMotor=0;homingState.queryKind=0;
    homingState.seenRunning[0]=homingState.seenRunning[1]=false;
    notice(homingState.axis==0?"HOME_X_RUNNING":"HOME_Y_RUNNING");
    return;
  }
  if(homingState.stage==HomeSeeking || homingState.stage==HomeStopping) {
    if(homingState.stage==HomeStopping && now-homingState.stopMs>=100 &&
       (!homingState.stopSent || now-homingState.lastStopMs>=300)) {
      Zdt::stopAxes(true);
      homingState.stopSent=true;homingState.lastStopMs=now;
      homingState.nextQueryMs=now+30;
      return;
    }
    if(int32_t(now-homingState.nextQueryMs)>=0) {
      const bool stopped=homingState.stage==HomeStopping;
      uint8_t code;
      if(stopped) code=(homingState.queryKind&1)?0x3A:0x35;
      else code=(homingState.queryKind&1)?0x3A:0x3B;
      Zdt::sendQuery(homingState.queryMotor,code);
      homingState.queryMotor^=1;
      if(homingState.queryMotor==0) ++homingState.queryKind;
      homingState.nextQueryMs=now+30;
      return;
    }
    if(homingState.sampleAtMs && int32_t(now-homingState.sampleAtMs)>=0) {
      Zdt::queryCurrentAxes();
      homingState.sampleAtMs=now+500;
      homingState.nextQueryMs=now+40;
      return;
    }
  }
  if(homingState.stage==HomeSeeking) {
    if(now-homingState.seekMs>600 &&
       (Zdt::axes()[0].homeStartAck!=0x02 || Zdt::axes()[1].homeStartAck!=0x02)) {
      stopHoming(true,HomeRejected,"0x9A start ACK missing/rejected");return;
    }
    if(C::homingSyncStart && !homingState.syncFallback &&
       now-homingState.seekMs>C::homingSeekFallbackMs &&
       !homingState.seenRunning[0] && !homingState.seenRunning[1]) {
      Zdt::sendHomeStart(0,false);
      Zdt::sendHomeStart(1,false);
      homingState.syncFallback=true;
      notice("HOME_SYNC_FALLBACK immediate 0x9A");
    }
    if(now-homingState.seekMs>C::homingSeekTimeoutMs) {
      stopHoming(true,HomeTimeout,"axis seek exceeded timeout");return;
    }
    if(now-homingState.seekMs>C::homingFastContactBlankMs) {
      for(uint8_t i=0;i<2;++i) {
        if(!Zdt::axes()[i].stall || homingState.stallSeen[i]) continue;
        homingState.stallSeen[i]=true;
        noticef("HOME_STALL_FLAG M%u at=%lums",unsigned(i+1),
                static_cast<unsigned long>(now-homingState.seekMs));
        if(C::homingFastContact) {
          lastCycleState.fast[homingState.axis]=true;
          contactStop(now,i,"stall-flag");
          return;
        }
      }
    }
    for(uint8_t i=0;i<2;++i) {
      const Axis& a=Zdt::axes()[i];
      if(a.homeFlagsMs<=homingState.seekMs) continue;
      if(a.homeFlags&0x38) {
        stopHoming(true,HomeRejected,"driver homing failure");return;
      }
      if(a.homeFlags&0x04) homingState.seenRunning[i]=true;
      else if(homingState.seenRunning[i]) {
        contactStop(now,i,"homing-done");
        return;
      }
    }
    return;
  }
  if(homingState.stage==HomeWaitPeer) {serviceHomePeerWait(now);return;}
  if(homingState.stage==HomeStopping) {
    if(homingState.stopSent && Zdt::axes()[0].speedMs>homingState.stopMs+100 &&
       Zdt::axes()[1].speedMs>homingState.stopMs+100 &&
       Zdt::axes()[0].speedNowRpm==0 && Zdt::axes()[1].speedNowRpm==0) {
      homingState.stage=HomeReadPosition;homingState.stageMs=now;
      homingState.zeroSampleValid=false;
      Zdt::resetQueryTimer(now);return;
    }
    if(now-homingState.stopMs>2200)
      stopHoming(true,StopTimeout,"both motors did not stop");
    return;
  }
  if(homingState.stage==HomeReadPosition) {
    const uint32_t waited=now-homingState.stageMs;
    const bool hasPosition=Zdt::axes()[0].positionMs>homingState.stageMs &&
                           Zdt::axes()[1].positionMs>homingState.stageMs &&
                           now-Zdt::axes()[0].positionMs<C::freshMs &&
                           now-Zdt::axes()[1].positionMs<C::freshMs;
    if(waited>=kContactSettleTimeoutMs) {
      stopHoming(true,hasPosition?HomeTimeout:LostFeedback,
                 hasPosition?"position did not settle after contact":"position feedback after contact missing");
      return;
    }
    if(hasPosition && waited>=C::homingZeroSettleMs) {
      if(!homingState.zeroSampleValid) {
        homingState.zeroRaw0=Zdt::axes()[0].raw;homingState.zeroRaw1=Zdt::axes()[1].raw;
        homingState.zeroSampleMs=now;homingState.zeroSampleValid=true;
        return;
      }
      if(now-homingState.zeroSampleMs<C::homingZeroSampleGapMs ||
         int32_t(Zdt::axes()[0].positionMs-homingState.zeroSampleMs)<=0 ||
         int32_t(Zdt::axes()[1].positionMs-homingState.zeroSampleMs)<=0) return;
      const int64_t d0=Zdt::axes()[0].raw-homingState.zeroRaw0;
      const int64_t d1=Zdt::axes()[1].raw-homingState.zeroRaw1;
      const bool stable=d0<=C::homingZeroStableCounts && d0>=-C::homingZeroStableCounts &&
                        d1<=C::homingZeroStableCounts && d1>=-C::homingZeroStableCounts;
      if(!stable) {
        homingState.zeroRaw0=Zdt::axes()[0].raw;homingState.zeroRaw1=Zdt::axes()[1].raw;
        homingState.zeroSampleMs=now;
        return;
      }
      noticef("HOME_ZERO_SETTLE dM1=%ld dM2=%ld after=%lums",
              long(d0),long(d1),now-homingState.stageMs);
      if(homingState.axis==0) {
        gantrySetXZero(x2()-2*gantryCalibration().xMax);
        homingState.axis=1;
        setHomeStep(C::homeStepBetween);
        notice("HOME_X_MAX_SET");
        homingState.stage=HomePauseAxes;homingState.stageMs=now;
      } else {
        gantrySetYZero(y2());
        finishHomingRest();
        homingState.zeroRaw0=Zdt::axes()[0].raw;homingState.zeroRaw1=Zdt::axes()[1].raw;
        homingState.stage=HomeRestSettle;homingState.stageMs=millis();
      }
      return;
    }
    return;
  }
  if(homingState.stage==HomePauseAxes) {
    if(now-homingState.stageMs<C::homingAxisPauseMs) return;
    lastCycleState.pauseMs=now-homingState.stageMs;
    if((Zdt::axes()[0].homeFlags&0x04) || (Zdt::axes()[1].homeFlags&0x04)) {
      Zdt::interruptAxes();
      noticef("HOME_STATE_STUCK M1:%u M2:%u; 0x9C re-sent",
              unsigned(Zdt::axes()[0].homeFlags&0x04)?1u:0u,
              unsigned(Zdt::axes()[1].homeFlags&0x04)?1u:0u);
    }
    homingState.stage=HomeConfigureM1;homingState.configRetries=0;
    sendHomeConfigFor(0);
    notice("HOME_Y_CONFIG M1+ M2-");return;
  }
}

namespace {
bool homeRunning=false,homeCancelled=false;
enum class GripHomeSource { Manual, Boot, AfterDrop };
using Homing::CurrentSamples;
using Homing::GripSeekJudge;
using Homing::SeekOutcome;
using Homing::kGripContactRpm;

void reportSamples(const CurrentSamples& samples,const char* stage) {
  noticef("GRIP_CURRENT %s n=%lu min=%u avg=%lu peak=%u mA",stage,
          static_cast<unsigned long>(samples.count),unsigned(samples.min),
          static_cast<unsigned long>(samples.average()),unsigned(samples.peak));
}

void gripYield(uint32_t ms) {gripWait(ms);}
bool gripCancelled() {return gripActionAborted();}

void waitGripBusQuiet() {
  const uint32_t start=millis();
  while(millis()-Zdt::gripper().lastByteMs<20 && millis()-start<100 && !gripActionAborted())
    gripWait(1);
}

uint8_t sendGripSettingOnce(Zdt::GripSetting setting,uint16_t arg=0,uint32_t timeout=180) {
  waitGripBusQuiet();
  if(gripActionAborted()) return 0xFF;
  return Zdt::sendGripperSetting(setting,arg,timeout,gripYield,gripCancelled);
}

bool applyGripSetting(Zdt::GripSetting setting,uint16_t arg,const char* name) {
  for(uint8_t attempt=1;attempt<=3 && !gripActionAborted();++attempt) {
    const uint8_t result=sendGripSettingOnce(setting,arg);
    if(result==0x02) return true;
    noticef("GRIP_HOME %s cmd=0x%02X ack=0x%02X try=%u",name,
            unsigned(Zdt::gripSettingCommand(setting)),unsigned(result),unsigned(attempt));
    if(result==0xEE) break;
    gripWait(40);
  }
  return false;
}

bool applyGripHomeConfig(uint16_t detectMa,const char* name) {
  for(uint8_t attempt=1;attempt<=3 && !gripActionAborted();++attempt) {
    waitGripBusQuiet();
    if(gripActionAborted()) return false;
    const uint8_t result=Zdt::sendGripperHomingConfigSetting(detectMa,C::gripHomeSeekMs,180,
                                                             gripYield,gripCancelled);
    if(result==0x02) return true;
    noticef("GRIP_HOME %s cmd=0x4C ack=0x%02X try=%u",name,
            unsigned(result),unsigned(attempt));
    if(result==0xEE) break;
    gripWait(40);
  }
  return false;
}

bool setHomeCurrent(uint16_t ma) {
  if(!applyGripSetting(Zdt::GripSetting::Current,ma,"current")) return false;
  setGripCurrentSetMa(ma);
  gripWait(100);
  return !gripActionAborted();
}

bool readGripFlags(uint8_t& flags) {
  for(uint8_t n=0;n<3 && !gripActionAborted();++n) {
    waitGripBusQuiet();
    if(gripActionAborted()) return false;
    const uint32_t before=Zdt::gripper().flagsMs;
    Zdt::queryGripper(0x3A);gripWait(35);
    if(Zdt::gripper().flagsMs!=before) {flags=Zdt::gripper().flags;return true;}
  }
  return false;
}

bool verifyDriveReady(const char* phase) {
  for(uint8_t n=0;n<3 && !gripActionAborted();++n) {
    uint8_t flags=0;
    if(!readGripFlags(flags)) {
      noticef("GRIP_HOME %s no drive status",phase);return false;
    }
    if((flags&0x0D)==0x01) {
      noticef("GRIP_HOME %s drive flags=0x%02X",phase,unsigned(flags));return true;
    }
    if(n==2) break;
    if(flags&0x0C) {
      const uint8_t result=sendGripSettingOnce(Zdt::GripSetting::ClearFault);
      noticef("GRIP_HOME %s clear ack=0x%02X",phase,unsigned(result));
    }
    if(!(flags&0x01)) {
      const uint8_t result=sendGripSettingOnce(Zdt::GripSetting::Enable);
      noticef("GRIP_HOME %s enable ack=0x%02X",phase,unsigned(result));
    }
    gripWait(40);
  }
  noticef("GRIP_HOME %s drive not ready flags=0x%02X",phase,unsigned(Zdt::gripper().flags));
  return false;
}

bool softerBootRetry=false;
SeekOutcome lastSeekOutcome=SeekOutcome::Cancelled;

// 上次寻挡若未正常退出，驱动可能仍在回零；先中断并确认已退出，未确认不重发。
bool ensureNotHoming() {
  for(uint8_t n=0;n<3 && !gripActionAborted();++n) {
    waitGripBusQuiet();
    if(gripActionAborted()) return false;
    const uint32_t before=Zdt::gripper().homeFlagsMs;
    Zdt::queryGripper(0x3B);gripWait(35);
    if(Zdt::gripper().homeFlagsMs==before) return false;  // 无应答，不重发
    if(!(Zdt::gripper().homeFlags&0x04)) return true;     // 已不在回零
    Zdt::interruptGripper();
    notice("GRIP_HOME pre_seek 0x9C; drive still homing");
    gripWait(300);
  }
  return false;
}

bool seekClosedLimit(bool probeCurrent,bool fromBoot) {
  const uint16_t detectMa=fromBoot && softerBootRetry?C::gripBootRetryDetectMa:C::gripHomeDetectMa;
  softerBootRetry=false;
  if(fromBoot) noticef("GRIP_HOME detect=%umA",unsigned(detectMa));
  const uint32_t timeout=C::gripHomeSeekMs;
  if(!ensureNotHoming()) {
    lastSeekOutcome=SeekOutcome::StillHoming;
    notice("GRIP_HOME pre_seek not confirmed idle");
    return false;
  }
  if(!applyGripSetting(Zdt::GripSetting::RearAngle,10,"rear_angle")) {
    lastSeekOutcome=SeekOutcome::Silent;return false;
  }
  gripWait(20);
  if(!applyGripHomeConfig(detectMa,"seek_config")) {
    lastSeekOutcome=SeekOutcome::Silent;return false;
  }
  gripWait(60);
  const uint8_t startResult=sendGripSettingOnce(Zdt::GripSetting::HomeStart,0,100);
  if(startResult!=0x02 && startResult!=0xFF) {
    noticef("GRIP_HOME seek_start ack=0x%02X",unsigned(startResult));
    lastSeekOutcome=SeekOutcome::Silent;return false;
  }
  if(startResult==0xFF) notice("GRIP_HOME seek_start no ACK; checking homing status");
  GripSeekJudge judge;
  judge.begin(fromBoot,detectMa,millis());
  bool found=false;
  CurrentSamples moving,slow;
  while(!gripActionAborted()) {
    const uint32_t now=millis();
    if(judge.overallTimeout(now,timeout)) {lastSeekOutcome=SeekOutcome::SeekTimeout;break;}
    if(judge.replyTimedOut(now)) {lastSeekOutcome=SeekOutcome::Silent;break;}
    if(judge.notRunningYet(now)) break;  // 交给循环后的“已在挡块”判定
    const uint32_t before=Zdt::gripper().homeFlagsMs;
    Zdt::queryGripper(0x3B);gripWait(25);
    if(Zdt::gripper().homeFlagsMs==before) continue;
    const uint8_t homeFlags=Zdt::gripper().homeFlags;
    const GripSeekJudge::Decision decision=judge.feedFlags(homeFlags,now);
    if(decision==GripSeekJudge::Decision::Found) {
      found=true;lastSeekOutcome=SeekOutcome::Found;break;
    }
    if(decision==GripSeekJudge::Decision::DriverFailed) {
      lastSeekOutcome=SeekOutcome::DriverFailed;break;
    }
    if(decision==GripSeekJudge::Decision::NoProgress) {
      softerBootRetry=judge.softerRetry;
      noticef("GRIP_HOME no progress ms=%lu n=%lu min=%u avg=%lu peak=%u raw=%ld",
              (unsigned long)(now-judge.stillSinceMs),
              (unsigned long)judge.stillCurrent.count,unsigned(judge.stillCurrent.min),
              (unsigned long)judge.stillCurrent.average(),
              unsigned(judge.stillCurrent.peak),long(Zdt::gripper().position));
      lastSeekOutcome=SeekOutcome::NoProgress;break;
    }
    if(fromBoot && (homeFlags&0x04) && judge.sampleDue(now)) {
      judge.markSampled(now);
      const uint32_t posBefore=Zdt::gripper().positionReplies;
      Zdt::queryGripper(0x36);gripWait(20);
      const uint32_t speedBefore=Zdt::gripper().speedMs;
      Zdt::queryGripper(0x35);gripWait(20);
      if(gripActionAborted()) break;
      const uint32_t prior=Zdt::gripper().currentMs;
      Zdt::queryGripper(0x27);gripWait(20);
      const bool positionFresh=posBefore!=Zdt::gripper().positionReplies;
      const bool speedFresh=speedBefore!=Zdt::gripper().speedMs;
      const bool currentFresh=Zdt::gripper().currentMs!=prior;
      judge.feedMotion(now,Zdt::gripper().position,Zdt::gripper().speedNowRpm,
                       Zdt::gripper().phaseCurrentMa,
                       positionFresh,speedFresh,currentFresh);
      if constexpr(C::hostFeedback)   // 高密度快照：复用刚到达的反馈，不新增查询
        Diag::gripSample(fromBoot?1:2,homeFlags,Zdt::gripper().flags,
                         Zdt::gripper().position,Zdt::gripper().speedNowRpm,
                         Zdt::gripper().phaseCurrentMa,
                         (positionFresh?1:0)|(speedFresh?2:0)|(currentFresh?4:0));
    }
    if(probeCurrent && judge.sawRunning) {
      const uint32_t speedBefore=Zdt::gripper().speedMs;
      Zdt::queryGripper(0x35);gripWait(20);
      const uint32_t prior=Zdt::gripper().currentMs;
      Zdt::queryGripper(0x27);gripWait(20);
      const bool speedFresh=Zdt::gripper().speedMs!=speedBefore;
      const bool currentFresh=Zdt::gripper().currentMs!=prior;
      if(speedFresh && currentFresh) {
        CurrentSamples& samples=abs32(Zdt::gripper().speedNowRpm)<kGripContactRpm?slow:moving;
        samples.add(Zdt::gripper().phaseCurrentMa);
        if constexpr(C::hostFeedback)
          Diag::gripSample(2,Zdt::gripper().homeFlags,Zdt::gripper().flags,
                           Zdt::gripper().position,Zdt::gripper().speedNowRpm,
                           Zdt::gripper().phaseCurrentMa,
                           (speedFresh?2:0)|(currentFresh?4:0));
      }
    }
  }
  if(gripActionAborted()) lastSeekOutcome=SeekOutcome::Cancelled;
  if(!found && judge.alreadyClosed(Zdt::gripper().homeFlags,startResult==0x02,
                                   gripActionAborted())) {
    notice("GRIP_HOME seek: drive already at the closed stop");
    found=true;
    lastSeekOutcome=SeekOutcome::AlreadyClosed;
  }
  noticef("GRIP_HOME seek=%u flags=0x%X why=%s",unsigned(found),
          unsigned(Zdt::gripper().homeFlags),Homing::seekOutcomeText(lastSeekOutcome));
  if constexpr(C::hostFeedback)   // 成功路径同样记录结束事件
    Diag::gripSeekEnd(fromBoot?1:2,uint8_t(lastSeekOutcome),found?1:0);
  if(probeCurrent) {reportSamples(moving,"moving");reportSamples(slow,"low_rpm");}
  return found;
}

bool openToWorkingBase(int32_t target) {
  int32_t raw=0;
  if(!gripStoppedAt(raw)) return false;
  const int32_t pulses=countsToPulses(int64_t(target)-raw);
  if(pulses>=-C::gripAbsoluteTolerancePulses && pulses<=C::gripAbsoluteTolerancePulses) return true;
  if(pulses<=0 || pulses>C::gripStrokePulses) return false;
  const int32_t tolerance=C::gripAbsoluteTolerancePulses;
  const uint32_t duration=uint32_t(pulses)*60000UL/(C::gripHomeOpenRpm*C::pulsesPerRev);
  const uint32_t ackBefore=Zdt::gripper().ackCount;
  const int32_t from=raw;
  waitGripBusQuiet();
  if(gripActionAborted()) return false;
  Zdt::sendGripperMoveFrame(C::gripperUpReverse,uint32_t(pulses),C::gripHomeOpenRpm,C::gripperModeRelative);
  const uint32_t start=millis();
  while(millis()-start<duration+1600 && !gripActionAborted()) {
    gripWait(40);
    if(gripActionAborted()) return false;
    if(Zdt::gripper().ackCount!=ackBefore && Zdt::gripper().lastCommand==0xFD &&
       Zdt::gripper().lastResult!=0x02 && Zdt::gripper().lastResult!=0x9F) return false;
    const uint32_t flagsBefore=Zdt::gripper().flagsMs;
    Zdt::queryGripper(0x3A);gripWait(8);
    if(Zdt::gripper().flagsMs!=flagsBefore && (!(Zdt::gripper().flags&0x01) || (Zdt::gripper().flags&0x0C))) return false;
    if(!readGripRaw(raw)) return false;
    const int32_t remaining=countsToPulses(int64_t(target)-raw);
    if(remaining<-tolerance || countsToPulses(int64_t(raw)-from)<-tolerance) return false;
    if(remaining<=tolerance && gripStoppedAt(raw))
      return abs32(countsToPulses(int64_t(target)-raw))<=tolerance;
  }
  return false;
}
}

bool gripHomeInProgress() {return homeRunning;}
void cancelGripperHome() {if(homeRunning) homeCancelled=true;}
bool gripActionAborted() {return homeCancelled || Runtime::aborted() || Runtime::stopped();}

static bool runGripHome(GripHomeSource source,bool probeCurrent,int32_t openPulses) {
  const bool afterDrop=source==GripHomeSource::AfterDrop;
  const bool fromBoot=source==GripHomeSource::Boot;
  if(Runtime::active()!=afterDrop || Runtime::aborted() || homingState.stage!=HomeIdle ||
     (afterDrop ? (gantryFault() && gantryFaultReason()!=MoveTimeout) : (gantryMotion().running || gantryMotion().stopping)) ||
     gripMotionRunning() || gripGestureRunning() || gripHolding() || gripBootStep() ||
     ServoDriver::pulseUs()>C::servoUpLimitUs) {
    motionLog().println("ERR grip base requires raised Z and idle XY/gripper");
    return false;
  }
  const int32_t maxFromClosed=gripMaxPulses()-gripMinPulses();
  if(openPulses==0) openPulses=-gripMinPulses();
  if(openPulses<0 || openPulses>maxFromClosed-100) {
    motionLog().print("ERR grip base opening 100..");motionLog().println(maxFromClosed-100);
    return false;
  }
  homeRunning=true;homeCancelled=false;setGripGestureRunning(true);
  setGripBaseKnown(false);setGripperZeroValid(false);
  releaseGripHold();
  int32_t closedRaw=0;
  noticef("GRIP_HOME closing rpm=%u limit=%umA",unsigned(C::gripHomeRpm),unsigned(C::gripHomeCurrentMa));
  bool ok=setHomeCurrent(C::gripHomeCurrentMa) && verifyDriveReady("before_seek");
  if(!ok) lastSeekOutcome=SeekOutcome::Silent;
  if(ok) {
    ok=gripStoppedAt(closedRaw);
    if(!ok) notice("GRIP_HOME before_seek no stationary position");
  }
  if(ok) ok=seekClosedLimit(probeCurrent,fromBoot);
  if(ok) {
    ok=gripStoppedAt(closedRaw);
    if(!ok) notice("GRIP_HOME after_contact no stationary position");
  }
  if(ok) ok=verifyDriveReady("after_contact");
  if(ok) {
    const int32_t openCounts=roundDiv(int64_t(openPulses)*C::encoderPerRev,C::pulsesPerRev);
    const int32_t workingRaw=closedRaw+openCounts;
    noticef("GRIP_HOME stop_raw=%ld opening=%ld pulses",long(closedRaw),long(openPulses));
    ok=openToWorkingBase(workingRaw);
    if(ok) setGripperBaseRaw(workingRaw);
    else notice("GRIP_HOME opening did not reach the encoder target");
  }
  if(homeCancelled) softerBootRetry=false;
  if(!ok || homeCancelled) {
    Zdt::interruptGripper();
    gripWait(20);
    stopGripper();
    ok=false;
  }
  homeRunning=false;homeCancelled=false;setGripGestureRunning(false);
  if(ok) {
    setGripMinPulses(-openPulses);
    setGripMaxPulses(maxFromClosed-openPulses);
    setGripBaseKnown(true);setGripperZeroValid(true);
    setGripperSentNet(0);
    Zdt::sendGripperCurrent(gripCloseMaNow());
    setGripCurrentSetMa(gripCloseMaNow());
    setGripperReadyMs(millis()+300);
    motionLog().print("GRIP_BASE ready opening=");motionLog().print(openPulses);
    motionLog().print(" min=");motionLog().print(gripMinPulses());
    motionLog().print(" max=");motionLog().println(gripMaxPulses());
  } else if(!afterDrop) motionLog().println("ERR GRIP_HOME not established; see HOME log and status");
  refreshUi();
  return ok;
}

static bool runGripHomeManual(bool probeCurrent,int32_t openPulses) {
  return runGripHome(GripHomeSource::Manual,probeCurrent,openPulses);
}

static bool runGripHomeBoot() {
  return runGripHome(GripHomeSource::Boot,false,0);
}

static bool runGripHomeAfterDrop() {
  notice("GRIP_HOME after drop");
  const uint32_t started=millis();
  if(runGripHome(GripHomeSource::AfterDrop,false,0)) return true;
  if(Runtime::aborted() || millis()-started>=C::gripHomeSeekMs) return false;
  const uint32_t retryAt=millis()+400;
  while(int32_t(millis()-retryAt)<0 && !Runtime::aborted()) {
    serviceAll();
    delay(1);
  }
  if(!Runtime::aborted() && !(Zdt::gripper().homeFlags&0x30) &&
     (!gantryFault() || gantryFaultReason()==MoveTimeout)) {
    notice("GRIP_HOME retry after drop");
    if(runGripHome(GripHomeSource::AfterDrop,false,0)) return true;
  }
  if(!Runtime::aborted()) motionLog().println("ERR GRIP_HOME not established after drop");
  return false;
}

namespace Homing {
bool start() {
  operationCompleted=operationFailed=operationStopped=false;
  fullAfterXy=true;
  const bool ok=beginHoming();
  if(!ok) {fullAfterXy=false;operationFailed=true;}
  else {cancelHomingRetry();homeRetryUsed=false;}
  return ok;
}

bool startXY() {
  operationCompleted=operationFailed=operationStopped=false;
  fullAfterXy=false;
  requestHoming();
  return homingState.stage!=HomeIdle;
}

bool startGripper(Source source,bool probeCurrent,int32_t openPulses) {
  operationCompleted=operationFailed=operationStopped=false;
  bool ok=false;
  if(source==Source::Manual) ok=runGripHomeManual(probeCurrent,openPulses);
  else if(source==Source::Boot) ok=runGripHomeBoot();
  else ok=runGripHomeAfterDrop();
  operationCompleted=ok;
  operationFailed=!ok;
  return ok;
}

void service() {serviceHoming();}

void stop() {
  fullAfterXy=false;
  cancelHomingRetry();
  cancelGripperHome();
  if(homingState.stage!=HomeIdle) stopHoming(false,NoFault,"operator stop");
  operationStopped=true;
  operationCompleted=false;
  operationFailed=false;
}

bool active() {
  return homingState.stage!=HomeIdle || homingRetryPending() || gripHomeInProgress() || fullAfterXy;
}
bool completed() {return operationCompleted;}
bool failed() {return operationFailed;}

SeekOutcome lastGripperSeekOutcome() {return lastSeekOutcome;}
void resetGripperBootRetry() {softerBootRetry=false;}

Stage stage() {
  if(gripHomeInProgress() || fullAfterXy) return Stage::Gripper;
  if(homingState.stage!=HomeIdle) return Stage::Xy;
  if(operationFailed) return Stage::Failed;
  if(operationCompleted) return Stage::Done;
  if(operationStopped) return Stage::Stopped;
  return Stage::Idle;
}
}

bool homeGripper(bool probeCurrent,int32_t openPulses) {
  return Homing::startGripper(Homing::Source::Manual,probeCurrent,openPulses);
}
bool homeGripperAtBoot() {return Homing::startGripper(Homing::Source::Boot);}
bool homeGripperAfterDrop() {return Homing::startGripper(Homing::Source::AfterDrop);}
