#include "config.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "app/zaxis.h"
#include "common/diag.h"
#include "common/logger.h"
#include "common/math_utils.h"
#include "drivers/camera.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"

void serviceDiagnostics() {
  if constexpr(C::hostFeedback) {
    static Diag::XyCadence cadence;
    const auto& m=gantryMotion();
    if(m.running || m.stopping) {
      const auto& a=Zdt::axes()[0];
      const auto& b=Zdt::axes()[1];
      const uint32_t times[]={a.positionMs,a.speedMs,a.statusMs,b.positionMs,b.speedMs,b.statusMs};
      const uint8_t freshBits=cadence.take(millis(),m.startedMs,C::diagXyPeriodMs,times);
      if(freshBits)
        Diag::xySample(xSteps(),ySteps(),a.speedNowRpm,b.speedNowRpm,
                       a.lastFlags,b.lastFlags,uint8_t(gantryStatus()),freshBits);
    }
    Diag::service();
  }
}

void serviceWhileWaiting(uint32_t ms) {
  const uint32_t start=millis();
  while(millis()-start<ms) {
    Display::service();
    serviceUi();
    Usb::service();CameraLink::service();
    if(Runtime::aborted()) return;
    Zdt::serviceGripperRx();
    serviceGripperMotion();
    for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
    serviceQueries();
    if constexpr(C::hostFeedback) serviceDiagnostics();
    delay(1);
  }
}

void gripWait(uint32_t ms) {
  const uint32_t start=millis();
  while(millis()-start<ms) {
    Display::service();
    serviceUi();
    Usb::service();CameraLink::service();
    if(gripActionAborted()) return;
    if(gripHomeInProgress()) {
      for(Axis& axis:Zdt::axes()) Zdt::serviceAxis(axis);
      serviceQueries();serviceMotion();
    }
    Zdt::serviceGripperRx();
    if constexpr(C::hostFeedback) serviceDiagnostics();
    delay(1);
  }
}

void serviceAll() {
  Display::service();RealUI::serviceInput();Usb::service();CameraLink::service();
  Zdt::serviceGripperRx();
  serviceGripperMotion();
  for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
  serviceQueries();
  serviceMotion();
  serviceUi();
  if constexpr(C::hostFeedback) serviceDiagnostics();
}

bool waitForGantry(uint32_t limitMs) {
  const uint32_t start=millis();
  while(gantryMotion().running || gantryMotion().stopping) {
    serviceAll();
    if(Runtime::aborted()) return false;
    if(millis()-start>limitMs) {
      if(gantryMotion().running) failMotion(MoveTimeout);
      return false;
    }
    delay(1);
  }
  if(Runtime::active() && gantryFault()) return false;
  const uint32_t settleStart=millis();
  while(!stationary() && millis()-settleStart<2000) {serviceAll();delay(1);}
  return stationary();
}

bool waitGripperReady() {
  const uint32_t started=millis();
  while(int32_t(millis()-gripperReadyMs())<0) {
    Display::service();Usb::service();
    if(gripActionAborted()) return false;
    if(millis()-started>1800) {notice("GRIP_READY timeout");return false;}
    Zdt::serviceGripperRx();
    if constexpr(C::hostFeedback) serviceDiagnostics();
    delay(1);
  }
  return !Runtime::aborted();
}

namespace {
enum class Opening { Unknown, Short, Ready };

Opening recheckOpening(int32_t goal,bool &feedback);
}

bool ensureInspectionOpening() {
  if(Runtime::aborted() || !gripBaseKnown() || gripHolding() || gripMotionRunning() ||
     gripGestureRunning() || ServoDriver::pulseUs()>C::servoUpLimitUs || !stationary()) return false;
  const int32_t goal=inspectionOpeningPulses();
  bool feedback=syncGripNet();
  if(Runtime::aborted()) return false;
  if(feedback && abs32(gripperSentNet()-goal)<=C::gripAbsoluteTolerancePulses) return true;
  if(!feedback || gripperSentNet()>goal) {
    const Opening state=recheckOpening(goal,feedback);
    if(state!=Opening::Short) return state==Opening::Ready;
  }
  noticef("STAGE REOPEN target=%ld got=%ld",long(goal),long(gripperSentNet()));
  if(!waitGripperReady() || !stationary()) return false;
  const bool moved=gripGoto(goal,true);
  if(!waitGripperReady()) return false;
  feedback=syncGripNet();
  if(Runtime::aborted()) return false;
  if(moved && feedback && abs32(gripperSentNet()-goal)<=C::gripAbsoluteTolerancePulses) return true;
  return recheckOpening(goal,feedback)==Opening::Ready;
}

static bool liftForPick() {
  for(uint8_t n=1;n<=2 && !Runtime::aborted();++n) {
    noticef("Z_LIFT begin try=%u from=%d holding=%u",unsigned(n),int(ServoDriver::pulseUs()),unsigned(gripHolding()));
    if(raiseServo()) {
      serviceWhileWaiting(C::servoRaiseMs);
      if(Runtime::aborted()) return false;
      if(ServoDriver::pulseUs()==C::servoStartUs) {
        if(ServoDriver::contactPin()<0) {
          noticef("Z_LIFT done us=%d",int(ServoDriver::pulseUs()));
          return true;
        }
        if(gripHolding()) {
          for(uint8_t k=0;k<3 && !Runtime::aborted();++k) {
            const int16_t dip=int16_t(C::servoStartUs+C::zLiftFreeNudgeUs);
            ServoDriver::writeUs(dip);
            serviceWhileWaiting(C::zLiftFreeNudgeMs);
            if(Runtime::aborted()) return false;
            ServoDriver::writeAndRead(C::servoStartUs);
            serviceWhileWaiting(C::zLiftFreeSettleMs);
            if(ServoDriver::contactPin()<0) break;
          }
          if(ServoDriver::contactPin()<0) {
            noticef("Z_LIFT done (probe freed) us=%d",int(ServoDriver::pulseUs()));
            return true;
          }
          noticef("Z_LIFT continue with probe pressed us=%d touch=%u",
                  int(ServoDriver::pulseUs()),unsigned(ServoDriver::contactMask()));
          return true;
        }
      }
    }
    if(!Runtime::active() || Runtime::aborted()) break;
    noticef("Z_LIFT verify failed us=%d touch=%u",int(ServoDriver::pulseUs()),unsigned(ServoDriver::contactMask()));
    if(n==1) serviceWhileWaiting(200);
  }
  return false;
}

static bool clampSequence(bool& zOk,int16_t preOpenUs,PickSource source,bool& lifted) {
  Lighting::setSuspended(true);
  bool g=false;
  // 贴边按实际取件坐标判定；不能靠预张开高度区分（zPreOpenUs 与 zEdgePreOpenUs 可以相等）。
  const int16_t edgeTenths=int16_t(C::zEdgeMarginMm*10.0f);
  const bool trayEdge=source==PickSource::Tray &&
    (toTenths(xSteps())<=edgeTenths || toTenths(ySteps())<=edgeTenths);
  const int16_t zLimit=source==PickSource::Inspection?C::stagePickMaxUs
    :(trayEdge?C::zEdgeProbeMaxUs:C::zProbeMaxUs);
  zOk=zDescendToContact(preOpenUs,
                        source==PickSource::Inspection?nullptr:gripPreOpenToMax,zLimit);
  if(zOk && !Runtime::aborted()) {
    g=gripCloseUntilStall();
  }
  lifted=liftForPick();
  if(gripHolding()) cancelStripRestore();
  else requestStripRestore();
  return g;
}

namespace {
bool nearPoint(int32_t x,int32_t y,int32_t tx,int32_t ty) {
  const int32_t tolerance=toSteps(15);
  return abs32(x-tx)<=tolerance && abs32(y-ty)<=tolerance;
}

bool atStandby(int32_t x,int32_t y) {
  return nearPoint(x,y,toSteps(C::parkXTenths),toSteps(C::parkYTenths));
}

bool xyAt(int32_t tx,int32_t ty) {
  return calibrated() && stationary() && !Zdt::axes()[0].positionCandidatePending &&
         !Zdt::axes()[1].positionCandidatePending && nearPoint(xSteps(),ySteps(),tx,ty);
}

bool freshStoppedFeedback(const Axis& axis,uint32_t started) {
  return fresh(axis) && axis.enabled && !axis.stall && axis.speedNowRpm==0 &&
         !axis.positionCandidatePending && int32_t(axis.positionMs-started)>0 &&
         int32_t(axis.speedMs-started)>0 && int32_t(axis.statusMs-started)>0;
}

Opening recheckOpening(int32_t goal,bool &feedback) {
  feedback=false;
  const uint32_t since=millis();
  bool sampled=false;
  int32_t previous=0;
  bool retry=false;
  while(millis()-since<4400 && !Runtime::aborted()) {
    if(!retry && millis()-since>=2200) {
      retry=true;sampled=false;
      notice("OMEGA OPEN_RECHECK retry feedback only");
    }
    serviceWhileWaiting(sampled?60:20);
    if(Runtime::aborted() || gripHolding() || !gripBaseKnown() ||
       gripMotionRunning() || gripGestureRunning()) return Opening::Unknown;
    if(!freshStoppedFeedback(Zdt::axes()[0],since) || !freshStoppedFeedback(Zdt::axes()[1],since) ||
       millis()-Zdt::gripper().speedMs>C::freshMs || millis()-Zdt::gripper().flagsMs>C::freshMs ||
       int32_t(Zdt::gripper().speedMs-since)<=0 || Zdt::gripper().speedNowRpm!=0 ||
       int32_t(Zdt::gripper().flagsMs-since)<=0 || (Zdt::gripper().flags&0x0D)!=0x01) {
      sampled=false;
      continue;
    }
    feedback=syncGripNet();
    if(!feedback) {sampled=false;continue;}
    if(Runtime::aborted() || !stationary() || gripHolding() ||
       (Zdt::gripper().flags&0x0D)!=0x01 || Zdt::gripper().speedNowRpm!=0) return Opening::Unknown;
    const int32_t net=gripperSentNet();
    const int32_t tolerance=C::gripAbsoluteTolerancePulses;
    const int32_t upper=min<int32_t>(goal+C::gripOpeningOvershootPulses,
                                     gripMinPulses()+C::gripStrokePulses);
    if(sampled && abs32(net-previous)<=tolerance) {
      if(min(net,previous)>=goal-tolerance && max(net,previous)<=upper) {
        noticef("OMEGA OPEN_RECHECK target=%ld samples=%ld/%ld ok",long(goal),
                long(previous),long(net));
        return Opening::Ready;
      }
      if(max(net,previous)<goal-tolerance && min(net,previous)>=gripMinPulses()-tolerance)
        return Opening::Short;
    }
    previous=net;
    sampled=true;
  }
  return Opening::Unknown;
}

Opening openAtDrop(int32_t goal,int32_t x,int32_t y,bool &feedback) {
  const bool moved=gripGoto(goal);
  if(Runtime::aborted()) return Opening::Unknown;
  feedback=syncGripNet();
  if(moved && !gripHolding() && feedback && abs32(gripperSentNet()-goal)<=C::gripAbsoluteTolerancePulses)
    return Opening::Ready;
  if(!Runtime::active() || Runtime::aborted()) return Opening::Unknown;
  const Opening state=recheckOpening(goal,feedback);
  return xyAt(x,y) && !Runtime::aborted()?state:Opening::Unknown;
}

bool onInterruptedPath(int32_t tx,int32_t ty) {
  const int32_t margin=toSteps(15);
  const int32_t x=xSteps(),y=ySteps();
  if(tx<0 || ty<0 || tx>gantryCalibration().xMax || ty>gantryCalibration().yMax ||
     x<-margin || y<-margin || x>gantryCalibration().xMax+margin || y>gantryCalibration().yMax+margin) return false;
  for(uint8_t i=0;i<2;++i) {
    const int32_t start=gantryMotion().startPulse[i];
    const int32_t end=gantryMotion().active[i]?Zdt::axes()[i].targetPulse:start;
    const int32_t p=motorPos(Zdt::axes()[i]);
    if(p<min(start,end)-C::positionTolerancePulses || p>max(start,end)+C::positionTolerancePulses)
      return false;
  }
  return true;
}

bool recoverTravelFeedback(int32_t tx,int32_t ty) {
  const uint32_t stopAt=gantryMotion().stopStartedMs;
  uint32_t since=millis();
  int32_t held[2]={};
  bool sampled=false;
  notice("OMEGA LINK_WAIT checking both motors");
  while(millis()-stopAt<9000) {
    serviceAll();
    if(!Runtime::active() || Runtime::aborted() || !gantryFault() || gantryFaultReason()!=LostFeedback ||
       !calibrated() || Homing::xyStage()!=HomeIdle || gantryMotion().running || Runtime::recoveryPending() ||
       gripMotionRunning() || gripGestureRunning() || ServoDriver::pulseUs()>C::servoUpLimitUs ||
       ServoDriver::contactPin()>=0 || Zdt::axes()[0].stall || Zdt::axes()[1].stall) return false;
    if(!gantryMotion().stopping && freshStoppedFeedback(Zdt::axes()[0],since) && freshStoppedFeedback(Zdt::axes()[1],since)) {
      if(!onInterruptedPath(tx,ty)) {
        notice("OMEGA LINK_BLOCKED position outside interrupted move");
        return false;
      }
      if(sampled && abs32(motorPos(Zdt::axes()[0])-held[0])<=C::positionTolerancePulses &&
         abs32(motorPos(Zdt::axes()[1])-held[1])<=C::positionTolerancePulses) {
        gantryClearFault();
        updateStatus();refreshUi();
        noticef("OMEGA LINK_OK XY10=%d,%d target=%d,%d",toTenths(xSteps()),toTenths(ySteps()),
                toTenths(tx),toTenths(ty));
        return true;
      }
      for(uint8_t i=0;i<2;++i) held[i]=motorPos(Zdt::axes()[i]);
      sampled=true;since=millis();
    }
    delay(1);
  }
  // 超时只表示停稳尚未确认。上层须保留当前任务，等反馈可信再恢复，不能停批或盲补位移。
  notice("OMEGA LINK_TIMEOUT no verified stop");
  return false;
}

bool finishTravel(int32_t tx,int32_t ty,bool allowResume) {
  for(uint8_t attempts=0;;++attempts) {
    if(waitForGantry(max(uint32_t(60000),gantryMotion().timeoutMs+5000))) return true;
    if(!allowResume || !Runtime::active() || Runtime::aborted() ||
       !gantryFault() || gantryFaultReason()!=LostFeedback || attempts>=2 || !recoverTravelFeedback(tx,ty))
      return false;
    if(xyAt(tx,ty)) return true;
    noticef("OMEGA LINK_RESUME try=%u",unsigned(attempts+1));
    if(!moveCartesian(tx,ty)) return false;
  }
}

bool retryMove(int32_t tx,int32_t ty,const char *stage) {
  const uint32_t started=millis();
  while(millis()-started<1500) {
    serviceAll();
    if(Runtime::aborted() || !calibrated() || Homing::xyStage()!=HomeIdle ||
       ServoDriver::pulseUs()>C::servoUpLimitUs || (gantryFault() && gantryFaultReason()!=MoveTimeout)) return false;
    if(!gantryMotion().running && !gantryMotion().stopping && freshStoppedFeedback(Zdt::axes()[0],started) &&
       freshStoppedFeedback(Zdt::axes()[1],started)) {
      const int32_t margin=toSteps(15);
      const int32_t x=xSteps(),y=ySteps();
      if(x<-margin || x>gantryCalibration().xMax+margin || y<-margin || y>gantryCalibration().yMax+margin)
        return false;
      if(gantryFault()) {
        gantryClearFault();
        updateStatus();refreshUi();
      }
      if(xyAt(tx,ty)) return true;
      noticef("OMEGA XY_RETRY stage=%s",stage);
      return goToPoint(tx,ty);
    }
    delay(1);
  }
  return false;
}
}

bool goToPoint(int32_t tx,int32_t ty) {
  if(!calibrated() || !stationary() || ServoDriver::pulseUs()>C::servoUpLimitUs) return false;
  if(!xyAt(tx,ty) &&
     (!moveCartesian(tx,ty) || !finishTravel(tx,ty,true)))
    return false;
  const uint32_t stoppedAt=millis();
  while(millis()-stoppedAt<1500) {
    serviceAll();
    if(Runtime::stopped() || Runtime::aborted() || !stationary() || ServoDriver::pulseUs()>C::servoUpLimitUs) return false;
    if(freshStoppedFeedback(Zdt::axes()[0],stoppedAt) && freshStoppedFeedback(Zdt::axes()[1],stoppedAt))
      return xyAt(tx,ty);
    delay(1);
  }
  return false;
}

bool parkMachine() {
  return goToPoint(toSteps(C::parkXTenths),toSteps(C::parkYTenths));
}

bool openGripperToBase(bool stageRetract) {
  if(!gripBaseKnown() || gripMotionRunning() || gripGestureRunning() || gantryMotion().stopping ||
     ServoDriver::pulseUs()>C::servoUpLimitUs || !syncGripNet()) return false;
  releaseGripHold();
  gripRecoverDrive();
  if(Runtime::aborted()) return false;
  setGripGestureRunning(true);
  const uint16_t speed=gripperSentNet()<0?C::gripOpenSpeedRpm:C::gripRetractSpeedRpm;
  const bool reached=moveGripToRaw(gripperBaseRaw(),speed,true,stageRetract);
  setGripGestureRunning(false);
  if(reached) setGripperSentNet(0);
  else {stopGripper();syncGripNet();}
  refreshUi();
  return reached;
}

bool recalibrateGrip(const char *reason) {
  if(!Runtime::active() || Runtime::aborted() || gripHolding() || gripMotionRunning() ||
     gripGestureRunning() || gripHomeInProgress() || ServoDriver::pulseUs()!=C::servoStartUs ||
     ServoDriver::contactPin()>=0 || !calibrated() || !stationary()) return false;
  const uint32_t started=millis();
  noticef("OMEGA GRIP_REBASE reason=%s net=%ld",reason,long(gripperSentNet()));
  if(!waitGripperReady() || !stationary() || Runtime::aborted()) return false;
  const bool ready=homeGripperAfterDrop() && !Runtime::aborted() &&
                   syncGripNet() && gripperAtWorkingBase() && stationary();
  noticef("OMEGA GRIP_REBASE ok=%u elapsed=%lums",unsigned(ready),
          static_cast<unsigned long>(millis()-started));
  return ready;
}

namespace {
// 到达投放点后的张爪、确认与等待。只认识点位与是否复检台。
bool dropAtDestination(int32_t dropX,int32_t dropY,bool toStage,PickCompletion& result) {
  if(Runtime::aborted()) return false;
  Lighting::endVisionLighting();
  if(!waitGripperReady() || Runtime::aborted()) return false;
  if(toStage && (!lowerForInspectionDrop() || !xyAt(dropX,dropY))) {
    result.stageLowerFailed=true;
    if(!Runtime::aborted()) raiseServo();
    return false;
  }
  if(!xyAt(dropX,dropY)) {result.destinationMoveFailed=true;return false;}
  const int32_t dropOpening=gripMaxPulses();
  bool feedback=false;
  Opening opening=openAtDrop(dropOpening,dropX,dropY,feedback);
  if(opening==Opening::Short && waitGripperReady() && xyAt(dropX,dropY)) {
    notice("PICK_DROP_OPEN retry at destination");
    opening=openAtDrop(dropOpening,dropX,dropY,feedback);
  }
  if(opening==Opening::Short && Runtime::active() && !Runtime::aborted() &&
     !gripHolding() && xyAt(dropX,dropY)) {
    if(ServoDriver::pulseUs()!=C::servoStartUs && !liftForPick()) {
      result.liftFailed=true;
      return false;
    }
    if(!xyAt(dropX,dropY) || !recalibrateGrip("release_short")) {
      result.gripCalibrationFailed=true;
      return false;
    }
    feedback=false;
    if(waitGripperReady() && !Runtime::aborted() && xyAt(dropX,dropY)) {
      opening=openAtDrop(dropOpening,dropX,dropY,feedback);
    }
  }
  if(Runtime::aborted()) return false;
  // 若仍夹着件，说明开爪命令没有被接受（夹爪/龙门瞬时忙、反馈旧等）；
  // 保持夹持原地等待并重试开爪，不判释放失败、不停批；操作者 stop 仍然优先。
  uint32_t lastOpenRetryNotice=0;
  while(opening!=Opening::Ready && gripHolding() && Runtime::active() && !Runtime::aborted() &&
        xyAt(dropX,dropY)) {
    if(!lastOpenRetryNotice || millis()-lastOpenRetryNotice>=2000) {
      noticef("OMEGA OPEN_RETRY target=%ld feedback=%u net=%ld",
              long(dropOpening),unsigned(feedback),long(gripperSentNet()));
      lastOpenRetryNotice=millis();
    }
    Zdt::queryGripper(0x36);
    Zdt::queryGripper(0x3A);
    waitGripperReady();
    serviceWhileWaiting(80);
    feedback=false;
    opening=openAtDrop(dropOpening,dropX,dropY,feedback);
  }
  if(Runtime::aborted()) return false;
  const bool opened=opening==Opening::Ready;
  if(feedback)
    noticef("PICK_DROP_OPEN target=%ld actual=%ld verified=%u",long(dropOpening),
            long(gripperSentNet()),unsigned(opened));
  else noticef("PICK_DROP_OPEN target=%ld feedback unavailable",long(dropOpening));
  if(!opened) {
    // 释放未确认时保持当前姿态，交给 Omega 自动复核，不能当作投放成功或整批终止。
    result.releaseUnconfirmed=true;
    if(toStage) notice("STAGE release unconfirmed; holding XY/Z");
    else requestStripRestore();
    return false;
  }
  result.openedAtDrop=true;
  Lighting::setCam2Light(true);
  serviceWhileWaiting(C::pickDropMs);
  if(Runtime::aborted()) return false;
  return true;
}
}

bool pickupTray(int32_t tx,int32_t ty,int16_t preOpenUs,PickCompletion& result) {
  result=PickCompletion{};
  if(!Runtime::active()) {notice("PICK_BLOCKED competition not active");return false;}
  if(!gripBaseKnown()) {motionLog().println("ERR run grip base before pick");return false;}
  if(atStandby(tx,ty)) {
    result.approachFailure=PickApproachFailure::Standby;
    notice("PICK_BLOCKED target overlaps standby point");
    return false;
  }
  Lighting::setSuspended(true);
  motionLog().println("PICK moving; waiting for the gantry");
  if(!goToPoint(tx,ty) && !(Runtime::active() && !Runtime::aborted() &&
                            retryMove(tx,ty,"approach"))) {
    result.approachFailure=PickApproachFailure::PositionUnconfirmed;
    noticef("PICK_BLOCKED XY actual=%d,%d target=%d,%d (0.1 mm)",
            toTenths(xSteps()),toTenths(ySteps()),toTenths(tx),toTenths(ty));
    requestStripRestore();
    return false;
  }
  if(atStandby(xSteps(),ySteps())) {
    result.approachFailure=PickApproachFailure::Standby;
    notice("PICK_BLOCKED gantry remains at standby point");
    requestStripRestore();
    return false;
  }
  noticef("PICK_AT_TARGET XY=%d,%d (0.1 mm)",toTenths(xSteps()),toTenths(ySteps()));
  bool zOk=false;
  if(preOpenUs==0) preOpenUs=C::pickPreOpenUs(toTenths(xSteps())*0.1f,toTenths(ySteps())*0.1f);
  if(Runtime::aborted()) return false;
  bool lifted=false;
  const bool g=clampSequence(zOk,preOpenUs,PickSource::Tray,lifted);
  if(!lifted) {
    result.liftFailed=true;
    notice("PICK lift not confirmed; no XY or release");
    return false;
  }
  if(Runtime::aborted()) return false;
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成（XY 静止，采样时点等价）
    char xb[12],yb[12];
    tenthsText(xb,sizeof(xb),xSteps());
    tenthsText(yb,sizeof(yb),ySteps());
    motionLog().print("PICK x=");motionLog().print(xb);
    motionLog().print(" y=");motionLog().print(yb);
    motionLog().print(" z=");motionLog().print(zOk?1:0);
    motionLog().print(" grip=");motionLog().print(g?1:0);
    motionLog().print(" z_us=");motionLog().println(ServoDriver::pulseUs());
  }
  if(!zOk || !g) {
    result.graspFailed=true;
    notice("PICK_BLOCKED descent or close failed");
    return false;
  }
  if(!gripNetSane()) {
    result.gripperPositionInvalid=true;
    return false;
  }
  return true;
}

bool pickupStage(int32_t tx,int32_t ty,PickCompletion& result) {
  result=PickCompletion{};
  if(!Runtime::active()) {notice("PICK_BLOCKED competition not active");return false;}
  if(!gripBaseKnown()) {motionLog().println("ERR run grip base before pick");return false;}
  if(atStandby(tx,ty)) {
    result.approachFailure=PickApproachFailure::Standby;
    notice("PICK_BLOCKED target overlaps standby point");
    return false;
  }
  Lighting::setSuspended(true);
  motionLog().println("PICK moving; waiting for the gantry");
  if(!goToPoint(tx,ty) && !(Runtime::active() && !Runtime::aborted() &&
                            retryMove(tx,ty,"approach"))) {
    result.approachFailure=PickApproachFailure::PositionUnconfirmed;
    noticef("PICK_BLOCKED XY actual=%d,%d target=%d,%d (0.1 mm)",
            toTenths(xSteps()),toTenths(ySteps()),toTenths(tx),toTenths(ty));
    requestStripRestore();
    return false;
  }
  if(atStandby(xSteps(),ySteps())) {
    result.approachFailure=PickApproachFailure::Standby;
    notice("PICK_BLOCKED gantry remains at standby point");
    requestStripRestore();
    return false;
  }
  noticef("PICK_AT_TARGET XY=%d,%d (0.1 mm)",toTenths(xSteps()),toTenths(ySteps()));
  bool zOk=false;
  if(!ensureInspectionOpening()) {
    result.openingFailed=true;
    return false;
  }
  if(Runtime::aborted()) return false;
  bool lifted=false;
  const bool g=clampSequence(zOk,0,PickSource::Inspection,lifted);
  if(!lifted) {
    result.liftFailed=true;
    notice("PICK lift not confirmed; no XY or release");
    return false;
  }
  if(Runtime::aborted()) return false;
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成（XY 静止，采样时点等价）
    char xb[12],yb[12];
    tenthsText(xb,sizeof(xb),xSteps());
    tenthsText(yb,sizeof(yb),ySteps());
    motionLog().print("PICK x=");motionLog().print(xb);
    motionLog().print(" y=");motionLog().print(yb);
    motionLog().print(" z=");motionLog().print(zOk?1:0);
    motionLog().print(" grip=");motionLog().print(g?1:0);
    motionLog().print(" z_us=");motionLog().println(ServoDriver::pulseUs());
  }
  if(!zOk || !g) {
    result.graspFailed=true;
    notice("PICK_BLOCKED descent or close failed");
    return false;
  }
  if(!gripNetSane()) {
    result.gripperPositionInvalid=true;
    return false;
  }
  return true;
}

bool placeOnStage(int32_t stageX,int32_t stageY,int32_t viewX,int32_t viewY,
                  PickCompletion& result) {
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成
    char bx_t[12],by_t[12];
    tenthsText(bx_t,sizeof(bx_t),stageX);
    tenthsText(by_t,sizeof(by_t),stageY);
    motionLog().print(" carrying to the re-identify stage ");
    motionLog().print(bx_t);
    motionLog().print(',');motionLog().println(by_t);
  }
  bool arrived=goToPoint(stageX,stageY);
  if(Runtime::active() && !arrived)
    arrived=gripHolding() && retryMove(stageX,stageY,"destination");
  if(!arrived) {
    result.destinationMoveFailed=true;
    motionLog().println("ERR destination move did not finish; not releasing");
    requestStripRestore();
    return false;
  }
  if(Runtime::aborted()) return false;
  if(!dropAtDestination(stageX,stageY,true,result)) return false;
  if((ServoDriver::pulseUs()!=C::servoStartUs && !liftForPick()) || Runtime::aborted() ||
     !xyAt(stageX,stageY)) {
    result.stageLiftFailed=true;
    return false;
  }
  noticef("STAGE CLEAR X10=%d Y10=%d Z=%d",int(C::stageViewXTenths),
          int(C::stageYTenths),int(ServoDriver::pulseUs()));
  const bool parkStarted=moveCartesian(viewX,viewY);
  const bool rel=true;
  if(Runtime::aborted()) return false;
  bool home=parkStarted && finishTravel(viewX,viewY,rel);
  if(!home || !xyAt(viewX,viewY))
    home=rel && retryMove(viewX,viewY,"stage_clear");
  result.gripperHomeFailed=!rel;
  result.gantryParked=home;
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成
    char hx[12],hy[12];
    tenthsText(hx,sizeof(hx),xSteps());
    tenthsText(hy,sizeof(hy),ySteps());
    motionLog().print("PICK opened_at_drop=1 keep_open=");
    motionLog().print(rel?1:0);
    motionLog().print(" home=");motionLog().print(home?1:0);
    motionLog().print(" xy=");motionLog().print(hx);
    motionLog().print(',');motionLog().print(hy);
    motionLog().print(" net=");motionLog().println(gripperSentNet());
  }
  requestStripRestore();
  return rel && home;
}

bool placeInBox(int32_t dropX,int32_t dropY,PickCompletion& result) {
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成
    char bx_t[12],by_t[12];
    tenthsText(bx_t,sizeof(bx_t),dropX);
    tenthsText(by_t,sizeof(by_t),dropY);
    motionLog().print(" carrying to box ");
    motionLog().print(bx_t);
    motionLog().print(',');motionLog().println(by_t);
  }
  bool arrived=goToPoint(dropX,dropY);
  if(Runtime::active() && !arrived)
    arrived=gripHolding() && retryMove(dropX,dropY,"destination");
  if(!arrived) {
    result.destinationMoveFailed=true;
    motionLog().println("ERR destination move did not finish; not releasing");
    requestStripRestore();
    return false;
  }
  if(Runtime::aborted()) return false;
  return dropAtDestination(dropX,dropY,false,result);
}

bool pushFromInspection(int32_t startX,int32_t y,int32_t endX) {
  if(startX!=toSteps(C::box5PushStartXTenths) || y!=toSteps(C::box5PushYTenths) ||
     endX!=toSteps(C::box5PushEndXTenths)) {
    notice("BOX5 PUSH_BLOCKED wrong points");
    return false;
  }
  if(!Runtime::active()) { notice("BOX5 PUSH_BLOCKED competition not active"); return false; }
  if(!gripBaseKnown() || gripHolding() || gripMotionRunning() || gripGestureRunning() ||
     !readyForXyMove() || !stationary() || ServoDriver::contactPin()>=0) {
    notice("BOX5 PUSH_BLOCKED pose not ready");
    return false;
  }
  if(!gripperAtWorkingBase()) {
    notice("BOX5 PUSH_CLOSE");
    if(!openGripperToBase(true) || Runtime::aborted()) {
      notice("BOX5 PUSH_CLOSE_FAILED");
      return false;
    }
  }
  if(!gripperAtWorkingBase() || gripHolding()) {
    notice("BOX5 PUSH_CLOSE_UNCONFIRMED");
    return false;
  }
  if(!goToPoint(startX,y)) {
    noticef("BOX5 PUSH_APPROACH_FAILED x10=%d y10=%d",toTenths(xSteps()),toTenths(ySteps()));
    return false;
  }
  if(Runtime::aborted()) return false;
  if(!lowerForBox5Push()) {
    notice("BOX5 PUSH_DESCEND_FAILED");
    return false;
  }
  if(Runtime::aborted()) return false;
  if(!syncGripNet() || !gripperAtWorkingBase() || ServoDriver::contactPin()>=0) {
    notice("BOX5 PUSH_GRIP_OR_Z_UNCONFIRMED");
    return false;
  }
  if(!startBox5PushMove(endX)) {
    notice("BOX5 PUSH_START_FAILED");
    return false;
  }
  const bool moved=waitForGantry(60000);
  if(Runtime::aborted()) return false;
  if(!moved || !xyAt(endX,y)) {
    noticef("BOX5 PUSH_MOVE_FAILED x10=%d y10=%d target10=%d,%d",
            toTenths(xSteps()),toTenths(ySteps()),toTenths(endX),toTenths(y));
    return false;
  }
  if(!raiseServo()) {
    notice("BOX5 PUSH_LIFT_FAILED");
    return false;
  }
  if(Runtime::aborted()) return false;
  if(!goToPoint(toSteps(C::parkXTenths),toSteps(C::parkYTenths))) {
    notice("BOX5 PUSH_PARK_FAILED");
    return false;
  }
  if(Runtime::aborted() || !stationary() || !gripperAtWorkingBase() ||
     ServoDriver::pulseUs()>C::servoUpLimitUs) {
    notice("BOX5 PUSH_END_POSE_INVALID");
    return false;
  }
  noticef("BOX5 PUSH_DONE x10=%d y10=%d",toTenths(xSteps()),toTenths(ySteps()));
  return true;
}

bool returnStandby(int32_t parkX,int32_t parkY,PickCompletion& result) {
  const bool parkStarted=moveCartesian(parkX,parkY);
  const bool rel=homeGripperAfterDrop();
  if(Runtime::aborted()) return false;
  bool home=parkStarted && finishTravel(parkX,parkY,rel);
  if(!home || !xyAt(parkX,parkY))
    home=rel && gripperAtWorkingBase() && retryMove(parkX,parkY,"park");
  result.gripperHomeFailed=!rel;
  result.gantryParked=home;
  if constexpr(C::hostFeedback) {   // 坐标文本仅调试版生成
    char hx[12],hy[12];
    tenthsText(hx,sizeof(hx),xSteps());
    tenthsText(hy,sizeof(hy),ySteps());
    motionLog().print("PICK opened_at_drop=1 grip_base=");
    motionLog().print(rel?1:0);
    motionLog().print(" home=");motionLog().print(home?1:0);
    motionLog().print(" xy=");motionLog().print(hx);
    motionLog().print(',');motionLog().print(hy);
    motionLog().print(" net=");motionLog().println(gripperSentNet());
  }
  requestStripRestore();
  return rel && home;
}
