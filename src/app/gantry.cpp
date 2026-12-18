#include "app/gantry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/real_ui.h"
#include "common/logger.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"

namespace {
Motion motionState;
Calibration calibrationState;
bool faultState=false;
FaultReason faultReasonState=NoFault;
Status statusState=Error;
bool xZeroValidState=false,yZeroValidState=false;
int64_t xZero2State=0,yZero2State=0;
uint16_t xyCurrentOverrideState=0;
Runtime::Query competitionActiveQuery=nullptr,competitionAbortedQuery=nullptr;
Runtime::Query startupStoppedQuery=nullptr,startupBusyQuery=nullptr;
Runtime::Query recoveryPendingQuery=nullptr;
Runtime::TravelTargetSetter travelTargetSetter=nullptr;

bool retryGateNow() {return Runtime::active() && Homing::xyStage()==HomeIdle;}
void onReferenceLost(uint8_t axis) {
  if(Homing::xyStage()==HomeIdle) handleReferenceLost(axis);
}
void onStall(uint8_t axis) {
  if(Homing::xyStage()==HomeIdle) handleStall(axis);
}
void onMoveRejected(uint8_t axis) {handleMoveRejected(axis);}
void onStopRejected(uint8_t axis) {handleStopRejected(axis);}

bool waitDriveIdle(uint32_t timeoutMs) {
  const uint32_t start=millis();
  for(;;) {
    Display::service();Usb::service();
    if(Runtime::stopped() || Runtime::aborted()) return false;
    bool still=true,fresh=true;
    for(const Axis& a:Zdt::axes()) {
      if(a.speedNowRpm!=0) still=false;
      if(millis()-a.speedMs>150) fresh=false;
    }
    if(still && fresh) return true;
    if(millis()-start>=timeoutMs) return false;
    for(Axis& a:Zdt::axes()) {
      Zdt::serviceAxis(a);
      if(millis()-a.speedMs>120) Zdt::queryAxis(a,0x35);
    }
    delay(2);
  }
}
}

const Motion& gantryMotion() {return motionState;}
const Calibration& gantryCalibration() {return calibrationState;}
bool gantryFault() {return faultState;}
FaultReason gantryFaultReason() {return faultReasonState;}
Status gantryStatus() {return statusState;}
void gantrySetFault(FaultReason reason) {faultState=true;faultReasonState=reason;statusState=Error;}
void gantryClearFault() {faultState=false;faultReasonState=NoFault;}
void gantrySetStatus(Status value) {statusState=value;}
void gantrySetLimits(int32_t xMax,int32_t yMax) {calibrationState.xMax=xMax;calibrationState.yMax=yMax;}
void gantryInvalidateZeros() {xZeroValidState=yZeroValidState=false;}
void gantrySetXZero(int64_t value) {xZero2State=value;xZeroValidState=true;}
void gantrySetYZero(int64_t value) {yZero2State=value;yZeroValidState=true;}
bool gantryXZeroValid() {return xZeroValidState;}
bool gantryYZeroValid() {return yZeroValidState;}
int64_t gantryXZero2() {return xZero2State;}
int64_t gantryYZero2() {return yZero2State;}
uint16_t gantryXyCurrentOverride() {return xyCurrentOverrideState;}
void gantrySetXyCurrentOverride(uint16_t value) {xyCurrentOverrideState=value;}

namespace Runtime {
void setQueries(Query competitionActive,Query competitionAborted,
                Query startupStopped,Query startupBusy) {
  competitionActiveQuery=competitionActive;
  competitionAbortedQuery=competitionAborted;
  startupStoppedQuery=startupStopped;
  startupBusyQuery=startupBusy;
}
void setRecoveryQuery(Query query) {recoveryPendingQuery=query;}
void setTravelTargetSetter(TravelTargetSetter setter) {travelTargetSetter=setter;}
bool active() {return competitionActiveQuery && competitionActiveQuery();}
bool aborted() {return competitionAbortedQuery && competitionAbortedQuery();}
bool stopped() {return startupStoppedQuery && startupStoppedQuery();}
bool busy() {return startupBusyQuery && startupBusyQuery();}
bool recoveryPending() {return recoveryPendingQuery && recoveryPendingQuery();}
void setTravelTarget(int32_t x,int32_t y) {
  if(travelTargetSetter) travelTargetSetter(x,y);
}
}

int32_t motorPos(const Axis& a) {
  return roundDiv((a.raw-a.origin)*C::pulsesPerRev,C::encoderPerRev);
}

int32_t x2() {return -motorPos(Zdt::axes()[1])-motorPos(Zdt::axes()[0]);}

int32_t y2() {return motorPos(Zdt::axes()[1])-motorPos(Zdt::axes()[0]);}

int32_t xSteps() {return (x2()-xZero2State)/2;}

int32_t ySteps() {return (y2()-yZero2State)/2;}

int16_t toTenths(int32_t steps) {
  const int32_t n=roundDiv(int64_t(steps)*C::travelTenthsPerRev,C::pulsesPerRev);
  return int16_t(clampValue<int32_t>(n,-C::maxDisplayedTenths,C::maxDisplayedTenths));
}

int32_t toSteps(int16_t tenths) {
  return roundDiv(int64_t(tenths)*C::pulsesPerRev,C::travelTenthsPerRev);
}

bool fresh(const Axis& a) {
  const uint32_t now=millis();
  return a.baseline && a.positionMs && a.statusMs && a.speedMs && a.timeouts<3 &&
         now-a.positionMs<C::freshMs && now-a.statusMs<C::freshMs &&
         now-a.speedMs<C::freshMs;
}

bool feedbackReady() {return fresh(Zdt::axes()[0]) && fresh(Zdt::axes()[1]);}

bool stationary() {
  return feedbackReady() && !faultState && Homing::xyStage()==HomeIdle &&
         !motionState.running && !motionState.stopping &&
         Zdt::axes()[0].enabled && Zdt::axes()[1].enabled &&
         Zdt::axes()[0].speedNowRpm==0 && Zdt::axes()[1].speedNowRpm==0 &&
         !Zdt::axes()[0].stall && !Zdt::axes()[1].stall;
}

void updateStatus() {
  if(Homing::xyStage()!=HomeIdle) {statusState=Moving;return;}
  if(faultState || !feedbackReady() || !Zdt::axes()[0].enabled || !Zdt::axes()[1].enabled ||
     Zdt::axes()[0].stall || Zdt::axes()[1].stall)
    statusState=Error;
  else if(motionState.stopping) statusState=Stopped;
  else if(motionState.running) statusState=Moving;
  else if(xZeroValidState && yZeroValidState && calibrationState.xMax>0 && calibrationState.yMax>0) statusState=Ready;
  else if(xZeroValidState || yZeroValidState) statusState=Partial;
  else statusState=Unhomed;
}

bool calibrated() {
  return xZeroValidState && yZeroValidState && calibrationState.xMax>0 && calibrationState.yMax>0;
}

void sendStop(bool includeGripper) {
  Zdt::stopAxes();
  if(includeGripper) stopGripper();
  motionState.running=false;motionState.stopping=true;motionState.stopStartedMs=millis();refreshUi();
}

void failMotion(FaultReason reason) {
  if(!faultState) faultReasonState=reason;
  const bool keepGrip=Runtime::active() && (gripHolding() ||
    ((reason==MoveTimeout || reason==LostFeedback) && gripHomeInProgress()));
  faultState=true;sendStop(!keepGrip);statusState=Error;
  noticef("FAULT=%u",unsigned(faultReasonState));
  if(reason==LostFeedback) {
    for(const Axis& a:Zdt::axes())
      noticef("LINK M%u age=%lu/%lu/%lu timeouts=%u reject=%lu",unsigned(a.index+1),
              (unsigned long)(millis()-a.positionMs),(unsigned long)(millis()-a.statusMs),
              (unsigned long)(millis()-a.speedMs),unsigned(a.timeouts),(unsigned long)a.positionRejects);
  }
  if(reason==StallM1 || reason==StallM2) {
    const Axis& a=Zdt::axes()[reason==StallM1?0:1];
    noticef("STALL M%u flags=0x%02X rpm=%d XY10=%d,%d",unsigned(a.index+1),
            unsigned(a.lastFlags),int(a.speedNowRpm),toTenths(xSteps()),toTenths(ySteps()));
  }
}

void abortMotion(const char* why) {
  sendStop(!Runtime::active() || (!gripHolding() && !gripHomeInProgress()));
  motionState.running=false;
  motionState.stopping=false;
  updateStatus();
  refreshUi();
  if(why) notice(why);
}

void stopMotion() {sendStop();statusState=(faultState || !feedbackReady())?Error:Stopped;}

bool startMotorMove(int32_t d0,int32_t d1,uint16_t speedRpm) {
  if(!stationary() || gripMotionRunning() || speedRpm==0) return false;
  motionState.push=false;
  const int32_t d[2]={d0,d1};
  const uint32_t big=max(uint32_t(abs32(d0)),uint32_t(abs32(d1)));
  if(big==0) {refreshUi();return true;}
  if(big>142000) return false;
  // 两路查询均结束后再发位置帧，避免单电机丢指令。
  const uint32_t settleStarted=millis();
  while(millis()-settleStarted<C::uartQuietMs) {
    Display::service();Usb::service();
    if(Runtime::stopped() || Runtime::aborted()) return false;
    for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
    if(!Zdt::axes()[0].pending && !Zdt::axes()[1].pending &&
       millis()-Zdt::axes()[0].lastByteMs>=12 &&
       millis()-Zdt::axes()[1].lastByteMs>=12) break;
    delay(1);
  }
  if(Zdt::axes()[0].pending || Zdt::axes()[1].pending ||
     millis()-Zdt::axes()[0].lastByteMs<12 ||
     millis()-Zdt::axes()[1].lastByteMs<12) {
    notice("MOVE_NOT_SENT query UART did not settle");
    return false;
  }
  if(!waitDriveIdle(400)) {
    notice("MOVE_NOT_SENT drive still busy");
    return false;
  }
  if(Runtime::stopped() || Runtime::aborted()) return false;
  uint32_t longest=0;
  bool sentAll=true;
  for(uint8_t i=0;i<2;++i) {
    motionState.active[i]=d[i]!=0;
    motionState.startPulse[i]=motorPos(Zdt::axes()[i]);
    if(!motionState.active[i]) continue;
    motionState.retried[i]=false;
    motionState.commandRepliesAtStart[i]=Zdt::axes()[i].commandReplies;
    const uint16_t speed=max(uint16_t(1),
       uint16_t((uint32_t(speedRpm)*abs32(d[i])+big/2)/big));
    if(!Zdt::sendPosition(Zdt::axes()[i],d[i],speed)) sentAll=false;
    const uint32_t estimate=uint32_t((uint64_t(abs32(d[i]))*60000)/
                                      (uint32_t(speed)*C::pulsesPerRev));
    longest=max(longest,estimate);
  }
  if(!sentAll) {
    abortMotion("MOVE_TX_INCOMPLETE; move aborted, no fault");
    return false;
  }
  motionState.running=true;motionState.stopping=false;motionState.jog=false;
  motionState.startedMs=millis();
  motionState.settleRaw[0]=Zdt::axes()[0].raw;
  motionState.settleRaw[1]=Zdt::axes()[1].raw;
  motionState.tolSinceMs=0;
  motionState.lastMoveMs=motionState.startedMs;
  motionState.noAckLogged=false;
  motionState.timeoutMs=min(uint32_t(600000),max(uint32_t(3000),longest*3+1000));
  statusState=Moving;refreshUi();return true;
}

bool moveCartesian(int32_t x,int32_t y) {
  if(ServoDriver::pulseUs()>C::servoUpLimitUs) return false;
  if(abs32(x)>71000 || abs32(y)>71000) return false;
  const int32_t dx=x-xSteps(),dy=y-ySteps();
  const int64_t d0=-int64_t(dx)-dy,d1=int64_t(dy)-dx;
  if(d0<INT32_MIN || d0>INT32_MAX || d1<INT32_MIN || d1>INT32_MAX) return false;
  if(!startMotorMove(int32_t(d0),int32_t(d1))) return false;
  if(Runtime::active()) Runtime::setTravelTarget(x,y);
  return true;
}

// 整个低 Z 推块例外都封装在这里：只有指定起点、Y、终点和推入高度同时满足，
// 且空爪在基准、机器静止时，才允许绕过 moveCartesian() 的 1250 µs 限制。
bool startBox5PushMove(int32_t targetX) {
  const int32_t x=xSteps(),y=ySteps();
  const int32_t startX=toSteps(C::box5PushStartXTenths);
  const int32_t lineY=toSteps(C::box5PushYTenths);
  const int32_t endX=toSteps(C::box5PushEndXTenths);
  const int32_t tolerance=toSteps(15);
  if(!Runtime::active() || Runtime::aborted() || Runtime::stopped() ||
     !calibrated() || !stationary() || gantryFault() ||
     Homing::xyStage()!=HomeIdle ||
     !gripBaseKnown() || gripHolding() || gripMotionRunning() || gripGestureRunning() ||
     !gripperAtWorkingBase() || ServoDriver::pulseUs()!=C::box5PushUs ||
     targetX!=endX || abs32(x-startX)>tolerance || abs32(y-lineY)>tolerance) {
    noticef("BOX5 PUSH_MOVE_REFUSED x10=%d y10=%d z=%d target=%d",
            toTenths(x),toTenths(y),int(ServoDriver::pulseUs()),toTenths(targetX));
    return false;
  }
  const int32_t dx=targetX-x;
  if(dx<=0) return false;
  const int64_t d0=-int64_t(dx),d1=-int64_t(dx);
  if(d0<INT32_MIN || d0>INT32_MAX || d1<INT32_MIN || d1>INT32_MAX ||
     !startMotorMove(int32_t(d0),int32_t(d1),C::box5PushSpeedRpm)) {
    notice("BOX5 PUSH_MOVE_START_FAILED");
    return false;
  }
  motionState.push=true;
  if(Runtime::active()) Runtime::setTravelTarget(targetX,y);
  noticef("BOX5 PUSH_MOVE from10=%d,%d to10=%d,%d",
          toTenths(x),toTenths(y),toTenths(targetX),toTenths(y));
  return true;
}

void jog(int8_t axis,int8_t direction,int16_t tenths) {
  if(!stationary()) {
    statusState=Error;refreshUi();
    noticef("JOG_NOT_READY fault=%u stall=%u%u moving=%u",
            unsigned(faultReasonState),unsigned(Zdt::axes()[0].stall),unsigned(Zdt::axes()[1].stall),
            unsigned(motionState.running));
    return;
  }
  const int32_t delta=direction*toSteps(tenths);
  int32_t x=xSteps(),y=ySteps();
  if(axis==0) x+=delta; else y+=delta;
  const bool under=(axis==0 && xZeroValidState && x<0) || (axis==1 && yZeroValidState && y<0);
  const bool over=(axis==0 && xZeroValidState && calibrationState.xMax>0 && x>calibrationState.xMax) ||
                  (axis==1 && yZeroValidState && calibrationState.yMax>0 && y>calibrationState.yMax);
  if(under || over || !moveCartesian(x,y)) {
    noticef("JOG_REJECT axis=%u dir=%d why=%u target=%ld,%ld max=%ld,%ld",
            unsigned(axis),int(direction),unsigned(under?1U:(over?2U:3U)),
            long(x),long(y),long(calibrationState.xMax),long(calibrationState.yMax));
    statusState=Error;refreshUi();
  } else {
    motionState.jog=true;
  }
}

void tenthsText(char* out,size_t n,int32_t steps) {
  const int16_t t=toTenths(steps);
  const int32_t a=abs32(t);
  snprintf(out,n,"%s%d.%d",t<0?"-":"",int(a/10),int(a%10));
}

bool readyForXyMove() {
  return !Runtime::stopped() && calibrated() && stationary() &&
         ServoDriver::pulseUs()<=C::servoUpLimitUs;
}

void serviceQueries() {
  const HomeStage stage=Homing::xyStage();
  if(stage!=HomeIdle && stage!=HomeWaitFeedback &&
     stage!=HomeReadPosition &&
     stage!=HomePauseAxes &&
     stage!=HomeRestSettle) return;
  Zdt::serviceQueries();
}

void handleReferenceLost(uint8_t axis) {
  xZeroValidState=yZeroValidState=false;
  failMotion(LostFeedback);
  noticef("POS_REFERENCE_LOST M%u; home required",unsigned(axis+1));
}

void handleStall(uint8_t axis) {
  if(motionState.running) failMotion(axis==0?StallM1:StallM2);
  else if(!faultState) {
    faultState=true;faultReasonState=axis==0?StallM1:StallM2;
    statusState=Error;refreshUi();
    noticef("FAULT=%u",unsigned(faultReasonState));
  }
}

void handleMoveRejected(uint8_t axis) {
  if(!motionState.running) return;
  noticef("MOVE_REJECT M%u result=0x%X; move aborted, no fault",
          unsigned(axis+1),unsigned(Zdt::axes()[axis].lastCmdResult));
  abortMotion("MOVE_ABORTED driver rejected the frame");
}

void handleStopRejected(uint8_t axis) {
  (void)axis;
  if(motionState.running) failMotion(CommandRejected);
}

void registerDriverHandlers() {
  Zdt::setReferenceLostHandler(onReferenceLost);
  Zdt::setStallHandler(onStall);
  Zdt::setMoveRejectedHandler(onMoveRejected);
  Zdt::setStopRejectedHandler(onStopRejected);
  Zdt::setRetryGate(retryGateNow);
}

void serviceMotion() {
  if(Homing::xyStage()!=HomeIdle) return;
  if(motionState.running) {
    if(!feedbackReady()) {failMotion(LostFeedback);return;}
    if(!motionState.noAckLogged && millis()-motionState.startedMs>600) {
      for(uint8_t i=0;i<2;++i) {
        if(motionState.active[i] &&
           Zdt::axes()[i].commandReplies<=motionState.commandRepliesAtStart[i]) {
          motionState.noAckLogged=true;
          noticef("MOVE_NO_ACK M%u; no fault, stillness decides",unsigned(i+1));
        }
      }
    }
    if(!motionState.push && millis()-motionState.startedMs>800) {
      for(uint8_t i=0;i<2;++i) {
        Axis& a=Zdt::axes()[i];
        if(!motionState.active[i] || motionState.retried[i] || a.accepted ||
           a.commandReplies>motionState.commandRepliesAtStart[i] ||
           abs32(motorPos(a)-motionState.startPulse[i])>4 ||
           !a.reached || a.stall || a.speedNowRpm!=0 ||
           Zdt::axes()[1-i].speedNowRpm!=0 ||
           millis()-a.positionMs>C::freshMs ||
           millis()-a.statusMs>C::freshMs ||
           a.pending || millis()-a.lastByteMs<12) continue;
        const int32_t remaining=a.targetPulse-motorPos(a);
        if(remaining==0) continue;
        const uint16_t speed=C::speedRpm;
        motionState.retried[i]=true;
        motionState.commandRepliesAtStart[i]=a.commandReplies;
        if(Zdt::sendPosition(a,remaining,speed)) {
          motionState.timeoutMs+=3000;
          motionState.lastMoveMs=millis();
          motionState.settleRaw[i]=a.raw;
          noticef("MOVE_RETRY M%u no ACK/no travel; remaining=%ld",
                  unsigned(i+1),long(remaining));
        } else {
          noticef("MOVE_RETRY_TX_FAILED M%u",unsigned(i+1));
        }
      }
    }
    bool positionChanged=false;
    for(uint8_t i=0;i<2;++i) {
      if(!motionState.active[i]) continue;
      const int64_t drift=Zdt::axes()[i].raw-motionState.settleRaw[i];
      if(drift>C::moveSettleDeadbandCounts || drift<-C::moveSettleDeadbandCounts) {
        motionState.settleRaw[i]=Zdt::axes()[i].raw;
        positionChanged=true;
      }
    }
    if(positionChanged) motionState.lastMoveMs=millis();
    const uint32_t elapsed=millis()-motionState.startedMs;
    const bool stoodStill=millis()-motionState.lastMoveMs>=C::moveSettleDoneMs;
    uint8_t why=0;
    for(uint8_t i=0;i<2;++i) {
      if(!motionState.active[i]) continue;
      const Axis& a=Zdt::axes()[i];
      if(!a.accepted) why|=0x01;
      if(!a.reached) why|=0x02;
      if(a.speedNowRpm!=0) why|=0x04;
      if(a.positionMs<=motionState.startedMs || a.statusMs<=motionState.startedMs ||
         a.speedMs<=motionState.startedMs) why|=0x08;
      if(abs32(motorPos(a)-a.targetPulse)>C::positionTolerancePulses) why|=0x10;
    }
    bool inTolerance=!motionState.jog;
    for(uint8_t i=0;i<2;++i) {
      if(!motionState.active[i]) continue;
      const Axis& a=Zdt::axes()[i];
      const bool fresh=a.positionMs>motionState.startedMs && a.statusMs>motionState.startedMs &&
                       a.speedMs>motionState.startedMs;
      if(a.speedNowRpm!=0 || !fresh ||
         abs32(motorPos(a)-a.targetPulse)>C::positionTolerancePulses) inTolerance=false;
    }
    if(inTolerance && millis()-motionState.lastMoveMs>=C::moveToleranceSettleMs) {
      if(!motionState.tolSinceMs) motionState.tolSinceMs=millis();
      if(millis()-motionState.tolSinceMs>=C::moveToleranceSettleMs) {
        noticef("MOVE_DONE_TOLERANCE why=0x%X dP=%ld/%ld after=%lums",
                unsigned(why),
                long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
                long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse),
                static_cast<unsigned long>(elapsed));
        motionState.running=false;
        updateStatus();refreshUi();return;
      }
    } else motionState.tolSinceMs=0;
    if(!motionState.jog && stoodStill && elapsed>=C::moveSettleDoneMs) {
      if(why&0x10) {
        noticef("MOVE_ABORTED_SHORT dP=%ld/%ld; target not reached",
                long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
                long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse));
        motionState.running=false;
        updateStatus();refreshUi();
        return;
      }
      noticef("MOVE_DONE_SHORT why=0x%X dP=%ld/%ld after=%lums",
              unsigned(why),
              long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
              long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse),
              static_cast<unsigned long>(elapsed));
      motionState.running=false;
      updateStatus();refreshUi();return;
    }
    if(elapsed>motionState.timeoutMs) {
      if(!stoodStill && elapsed<=motionState.timeoutMs+C::moveTimeoutSettleGraceMs &&
         Zdt::axes()[0].speedNowRpm==0 && Zdt::axes()[1].speedNowRpm==0 &&
         millis()-Zdt::axes()[0].positionMs<C::freshMs &&
         millis()-Zdt::axes()[1].positionMs<C::freshMs &&
         millis()-Zdt::axes()[0].speedMs<C::freshMs &&
         millis()-Zdt::axes()[1].speedMs<C::freshMs) return;
      if(motionState.jog) {
        motionState.jog=false;
        stopMotion();
        statusState=Error;refreshUi();
        notice("JOG_BLOCKED no travel into stop");
        return;
      }
      if(stoodStill) {
        if(why&0x10) {
          noticef("MOVE_ABORTED_TIMEOUT dP=%ld/%ld; target not reached",
                  long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
                  long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse));
          motionState.running=false;
          updateStatus();refreshUi();
          return;
        }
        noticef("MOVE_TIMEOUT_ACCEPTED why=0x%X dP=%ld/%ld rpm=%d/%d",
                unsigned(why),
                long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
                long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse),
                int(Zdt::axes()[0].speedNowRpm),int(Zdt::axes()[1].speedNowRpm));
        motionState.running=false;
        updateStatus();refreshUi();return;
      }
      noticef("MOVE_TIMEOUT why=0x%X dP=%ld/%ld rpm=%d/%d still_ms=%lu",
              unsigned(why),
              long(motorPos(Zdt::axes()[0])-Zdt::axes()[0].targetPulse),
              long(motorPos(Zdt::axes()[1])-Zdt::axes()[1].targetPulse),
              int(Zdt::axes()[0].speedNowRpm),int(Zdt::axes()[1].speedNowRpm),
              static_cast<unsigned long>(millis()-motionState.lastMoveMs));
      for(uint8_t i=0;i<2;++i) {
        if(!motionState.active[i]) continue;
        const Axis& a=Zdt::axes()[i];
        noticef("MOVE_WHY M%u accepted=%u reached=%u enabled=%u stall=%u speed=%d "
                "dP=%ld age=%lu/%lu/%lu",
                unsigned(i+1),unsigned(a.accepted),unsigned(a.reached),
                unsigned(a.enabled),unsigned(a.stall),int(a.speedNowRpm),
                long(motorPos(a)-a.targetPulse),
                static_cast<unsigned long>(millis()-a.positionMs),
                static_cast<unsigned long>(millis()-a.statusMs),
                static_cast<unsigned long>(millis()-a.speedMs));
      }
      failMotion(MoveTimeout);return;
    }
    bool done=true,settled=true;
    for(uint8_t i=0;i<2;++i) {
      if(!motionState.active[i]) continue;
      const Axis& a=Zdt::axes()[i];
      const bool fresh=a.positionMs>motionState.startedMs && a.statusMs>motionState.startedMs &&
                       a.speedMs>motionState.startedMs;
      const bool posOk=abs32(motorPos(a)-a.targetPulse)<=C::positionTolerancePulses;
      if(!a.accepted || !a.reached || a.speedNowRpm!=0 || !fresh || !posOk) done=false;
      if(!a.reached || a.speedNowRpm!=0 || !fresh || !posOk) settled=false;
    }
    if(done && millis()-motionState.startedMs>250) {
      motionState.running=false;
      updateStatus();refreshUi();
    } else if(settled && millis()-motionState.startedMs>800) {
      notice("MOVE_DONE_NO_ACK position reached; 0xFD ack missing");
      motionState.running=false;
      updateStatus();refreshUi();
    }
  } else if(motionState.stopping) {
    const bool stopped=feedbackReady() &&
      Zdt::axes()[0].speedMs>=motionState.stopStartedMs && Zdt::axes()[1].speedMs>=motionState.stopStartedMs &&
      Zdt::axes()[0].speedNowRpm==0 && Zdt::axes()[1].speedNowRpm==0;
    if(stopped) {
      motionState.stopping=false;updateStatus();refreshUi();
    } else if(millis()-motionState.stopStartedMs>C::stopTimeoutMs) {
      motionState.stopping=false;faultState=true;
      if(faultReasonState==NoFault) faultReasonState=StopTimeout;
      statusState=Error;refreshUi();
      noticef("FAULT=%u",unsigned(faultReasonState));
    }
  }
  if(!motionState.running && !motionState.stopping && !feedbackReady()) statusState=Error;
}

