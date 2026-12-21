#include "config.h"
#include "app/gantry.h"
#include "app/geometry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "app/vision.h"
#include "app/zaxis.h"
#include "common/logger.h"
#include "drivers/camera.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"
#include "logic/console.h"
#include "logic/recovery.h"
#include "logic/startup.h"
#include "stm32h7xx_hal.h"
namespace Competition {
bool active();
void setTravelTarget(int32_t x,int32_t y);
namespace {
using Vision::Channel;
enum class Phase : uint8_t { Idle, Parking, Request, Lighting, Waiting, Picking, Paused, Done };
enum class Scan : uint8_t { EmptyInspection, Tray, Inspection };
enum class PickLeg : uint8_t { TrayToStage, StageToBox };
struct BatchState {
  Vision::Target currentObject;
  int32_t targetX=0,targetY=0;
  int32_t destinationX=0,destinationY=0;
  uint16_t placed=0;
  uint16_t boxCount[C::omegaBoxCount]={};
  uint8_t retries=0;
  uint8_t emptyCount=0;
  bool singleItem=false;
  uint8_t recent[3]={},pendingCode=0;
  uint8_t recentType[3]={},pendingType=0; // UI 名称/图片图标编码（1..54 = (shape-1)*6+color）
  uint8_t typeBox[54]={};     // 类型码-1 → 动态分配的盒号（按首次出现顺序，最多 54 类）
  uint8_t nextTypeBox=1;
  uint8_t sceneRetries=0,recoverStreak=0;
  bool abortFlag=false,targetValid=false;
  const char* failure="";
};
Phase phase=Phase::Idle;
Scan scan=Scan::EmptyInspection;
BatchState batch;

// 分盒后预显本件，成功投放后才增加计数。box 用于落盒/计数，type 是 UI 名称/图片图标编码（1..54）。
void previewRoute(uint8_t box,uint8_t type) {
  batch.pendingCode=box;
  batch.pendingType=type;
  refreshUi();
}
void recordPlacement() {
  if(batch.placed>=3) {
    batch.recent[0]=batch.recent[1];batch.recent[1]=batch.recent[2];
    batch.recentType[0]=batch.recentType[1];batch.recentType[1]=batch.recentType[2];
  }
  batch.recent[batch.placed<3?batch.placed:2]=batch.pendingCode;
  batch.recentType[batch.placed<3?batch.placed:2]=batch.pendingType;
  batch.pendingCode=0;batch.pendingType=0;
  ++batch.placed;
  batch.recoverStreak=0;
}
uint32_t requestedAt=0,nextRequestAt=0,lastCameraProgress=0;
uint32_t inspectionDeadline=0;
uint32_t stopRequestedAt=0;
uint8_t cameraProgress=0;

Channel cameraChannel() {return scan==Scan::Tray?Channel::Tray:Channel::Inspection;}
const char *scanName() {
  switch(scan) {
    case Scan::EmptyInspection:return "check_platform";
    case Scan::Tray:return "tray";
    case Scan::Inspection:return "inspection";
  }
  return "";
}
void scheduleScan(Scan next,uint32_t delayMs=0) {
  scan=next;phase=Phase::Request;batch.sceneRetries=0;nextRequestAt=millis()+delayMs;
  if(next==Scan::Inspection)
    inspectionDeadline=millis()+delayMs+C::inspectionSearchBudgetMs;
}
void clearBatch() {
  for(uint16_t &count:batch.boxCount) count=0;
  for(uint8_t &box:batch.typeBox) box=0;
  batch.nextTypeBox=1;
  batch.placed=0;batch.pendingCode=0;batch.pendingType=0;
  for(uint8_t &code:batch.recent) code=0;
  for(uint8_t &type:batch.recentType) type=0;
  batch.emptyCount=batch.sceneRetries=batch.retries=0;batch.abortFlag=false;batch.failure="";batch.targetValid=false;
  batch.currentObject.x10=batch.currentObject.y10=0;
  batch.currentObject.shape=batch.currentObject.color=0;
  batch.destinationX=batch.destinationY=0;
  stopRequestedAt=0;
  batch.recoverStreak=0;
  Vision::clearIgnoredTarget();
}
// Omega 不停机约束：可恢复异常只能中止当前动作，不能让整批停在 PAUSED 等待人工重启。
// 保留持物状态与当前阶段，确认停稳、反馈和坐标可信后原地恢复。操作者 STOP 始终优先。
void markStopped(const char *why="operator_stop") {
  Lighting::endVisionLighting();
  batch.pendingCode=0;
  batch.failure=why;phase=Phase::Paused;
  motionLog().print("OMEGA PAUSED reason=");motionLog().print(why);
  motionLog().print(" placed=");motionLog().println(batch.placed);
  noticef("OMEGA paused: %s",why);
}

bool restoreEmptyGrip() {
  if(batch.abortFlag || gripHolding()) return false;
  if(gripperAtWorkingBase()) return true;
  if(gripBaseKnown() && openGripperToBase() && gripperAtWorkingBase()) return true;
  return !batch.abortFlag && recalibrateGrip("base_not_reached");
}

void pause(const char *why) {
  if(strcmp(why,"operator_stop_forced")==0) {markStopped(why);return;}
  if(batch.abortFlag || strcmp(why,"operator_stop")==0) {markStopped();return;}
  batch.pendingCode=0;
  batch.failure="";
  phase=Phase::Picking;
  batch.sceneRetries=0;batch.retries=0;batch.emptyCount=0;
  ++batch.recoverStreak;
  stopZMotion();
  if(gantryMotion().running && !gantryMotion().stopping) stopMotion();
  motionLog().print("OMEGA RECOVER reason=");motionLog().print(why);
  motionLog().println(" -> check gripper before rescan");
  noticef("OMEGA recover from %s",why);
  // TODO：抬升或空爪校准暂时失败要自动复核。未确认 Z 安全前保持 XY 静止。
  if(ServoDriver::pulseUs()>C::servoUpLimitUs && !raiseServo()) {markStopped(batch.abortFlag?"operator_stop":"z_lift_failed");return;}
  if(batch.abortFlag) {markStopped();return;}
  if(Recovery::plan(gripHolding(),batch.recoverStreak)==Recovery::Action::Abort) {
    markStopped(why);return;
  }
  if(stationary() && !gripperAtWorkingBase()) {
    if(ServoDriver::pulseUs()!=C::servoStartUs) raiseServo();
    if(!restoreEmptyGrip()) {
      markStopped(batch.abortFlag?"operator_stop":"grip_rebase_failed");return;
    }
  }
  scheduleScan(Scan::Tray,300);
}
bool insideTravel(int32_t x,int32_t y) {
  return x>=0 && x<=gantryCalibration().xMax && y>=0 && y<=gantryCalibration().yMax;
}

bool start(bool once) {
  if(active()) {motionLog().println("ERR omega already running");return false;}
  if(!gripperAtWorkingBase()) {
    motionLog().println("ERR omega needs a confirmed gripper base and net near zero");return false;
  }
  if(!Vision::linkUp(Channel::Tray) || !Vision::linkUp(Channel::Inspection) ||
     !readyForXyMove()) {
    motionLog().println("ERR omega needs homed XY, raised Z and both camera buses");return false;
  }
  const int32_t xp=toSteps(C::parkXTenths),yp=toSteps(C::parkYTenths);
  for(const auto &box:C::omegaRoutes) {
    if(!insideTravel(toSteps(box.xTenths),toSteps(box.yTenths))) {
      motionLog().println("ERR omega box outside travel");return false;
    }
  }
  if(!insideTravel(toSteps(C::stageViewXTenths),toSteps(C::stageYTenths)) ||
     !insideTravel(toSteps(C::stageXTenths),toSteps(C::stageYTenths)) || !insideTravel(xp,yp)) {
    motionLog().println("ERR omega box, standby or inspection platform outside travel");return false;
  }
  if(!insideTravel(toSteps(C::box5PushStartXTenths),toSteps(C::box5PushYTenths)) ||
     !insideTravel(toSteps(C::box5PushEndXTenths),toSteps(C::box5PushYTenths))) {
    motionLog().println("ERR omega box 5 push points outside travel");return false;
  }
  clearBatch();batch.singleItem=once;
  phase=Phase::Parking;
  setTravelTarget(xp,yp);

  if(abs32(xSteps()-xp)>toSteps(10) || abs32(ySteps()-yp)>toSteps(10))
    motionLog().println("OMEGA parking for camera view");
  if(!parkMachine() || batch.abortFlag) {pause(batch.abortFlag?"operator_stop":"park_failed");return false;}
  scheduleScan(Scan::Tray);
  motionLog().println(batch.singleItem?"OMEGA ONCE placed=0":"OMEGA START placed=0");
  return true;
}

bool retryPoseSafe() {
  return !batch.abortFlag && !gripHolding() && !gripGestureRunning() && !gripMotionRunning() &&
         ServoDriver::pulseUs()==C::servoStartUs && ServoDriver::contactPin()<0;
}

bool waitStoppedForRetry(bool beforeClear) {
  const uint32_t start=millis();
  uint32_t since=start;
  int32_t first[2]={};
  bool sampled=false;
  while(millis()-start<2200) {
    serviceAll();
    if(!retryPoseSafe() || Homing::xyStage()!=HomeIdle) return false;
    bool ready=!gantryMotion().running && !gantryMotion().stopping;
    for(const Axis& a:Zdt::axes()) {
      if(!fresh(a) || a.speedNowRpm!=0 || a.positionCandidatePending ||
         int32_t(a.speedMs-since)<=0 || int32_t(a.positionMs-since)<=0 ||
         int32_t(a.statusMs-since)<=0 || (!beforeClear && (a.stall || !a.enabled)) ||
         (beforeClear && ((!a.enabled && !a.stall) || a.pending || millis()-a.lastByteMs<12)))
        ready=false;
    }
    if(ready) {
      if(!beforeClear) return true;
      if(sampled && abs32(motorPos(Zdt::axes()[0])-first[0])<=C::positionTolerancePulses &&
         abs32(motorPos(Zdt::axes()[1])-first[1])<=C::positionTolerancePulses) return true;
      for(uint8_t i=0;i<2;++i) first[i]=motorPos(Zdt::axes()[i]);
      sampled=true;since=millis();
    }
    delay(1);
  }
  return false;
}

// 仅在停稳、坐标可信、清障后位置未变时恢复。
bool clearApproachFaultInPlace() {
  const FaultReason cause=gantryFaultReason();
  const bool stall=cause==StallM1 || cause==StallM2;
  noticef("OMEGA CLEAR_IN_PLACE fault=%u",unsigned(cause));
  if(Recovery::pending() || !gripBaseKnown() || !calibrated() || !waitStoppedForRetry(true) ||
     !gantryFault() || gantryFaultReason()!=cause || !calibrated() || !insideTravel(xSteps(),ySteps()) ||
     (!stall && (Zdt::axes()[0].stall || Zdt::axes()[1].stall))) {
    notice("OMEGA CLEAR_BLOCKED before clear: check pose and stopped feedback");
    return false;
  }
  const int32_t stopped[2]={motorPos(Zdt::axes()[0]),motorPos(Zdt::axes()[1])};
  noticef("OMEGA XY_STOPPED flags=0x%02X/0x%02X",unsigned(Zdt::axes()[0].lastFlags),
          unsigned(Zdt::axes()[1].lastFlags));
  if(!Recovery::request()) return false;
  while(millis()-Recovery::startedAtMs()<C::replyTimeoutMs && retryPoseSafe() &&
        (!Zdt::axes()[0].clearAck || !Zdt::axes()[1].clearAck)) {
    serviceAll();delay(1);
  }
  if(Zdt::axes()[0].clearAck && Zdt::axes()[1].clearAck && retryPoseSafe() &&
     waitStoppedForRetry(false) && calibrated() && gantryFault() && gantryFaultReason()==cause &&
     insideTravel(xSteps(),ySteps()) &&
     abs32(motorPos(Zdt::axes()[0])-stopped[0])<=C::positionTolerancePulses &&
     abs32(motorPos(Zdt::axes()[1])-stopped[1])<=C::positionTolerancePulses) {
    Recovery::service();
    if(!Recovery::pending() && stationary()) {
      noticef("OMEGA CLEARED_IN_PLACE XY10=%d,%d",toTenths(xSteps()),toTenths(ySteps()));
      return true;
    }
  }
  Recovery::cancel();
  noticef("OMEGA CLEAR_BLOCKED ack=0x%02X/0x%02X flags=0x%02X/0x%02X",
          unsigned(Zdt::axes()[0].clearResult),unsigned(Zdt::axes()[1].clearResult),
          unsigned(Zdt::axes()[0].lastFlags),unsigned(Zdt::axes()[1].lastFlags));
  return false;
}

bool resetForRetry(PickLeg leg,bool approachFailed) {
  const bool handoff=leg==PickLeg::TrayToStage;
  if(!retryPoseSafe() || Homing::xyStage()!=HomeIdle) return false;
  if(gantryFault()) {
    if(!approachFailed) return false;
    const bool stall=gantryFaultReason()==StallM1 || gantryFaultReason()==StallM2;
    // TODO：托盘接近时的可恢复堵转也需停稳后原地清障，不能因阶段不同就放弃整批或自动回零。
    if(stall && (handoff || scan!=Scan::Inspection)) return false;
    if(!stall && gantryFaultReason()!=MoveTimeout) return false;
    if(!clearApproachFaultInPlace()) return false;
  } else if(approachFailed && !waitStoppedForRetry(false)) return false;
  if(batch.abortFlag || !stationary() || !calibrated() || ServoDriver::contactPin()>=0) return false;
  if(handoff) {
    if(!gripperAtWorkingBase() && !homeGripperAfterDrop()) return false;
    if(batch.abortFlag || !parkMachine() || !gripperAtWorkingBase()) return false;
    Vision::complete(1,Channel::Tray);
    scheduleScan(Scan::EmptyInspection,400);
  } else {
    if(!ensureInspectionOpening() || batch.abortFlag ||
       !goToPoint(toSteps(C::stageViewXTenths),toSteps(C::stageYTenths))) return false;
    if(batch.abortFlag) return false;
    Vision::Target selected;
    if(Vision::selected(selected,Channel::Inspection) &&
       !Vision::complete(1,Channel::Inspection)) return false;
    notice("OMEGA RETRY_VIEW inspection; rescan Cam2");
    scheduleScan(Scan::Inspection,400);
  }
  return true;
}

bool confirmPick(const PickCompletion& result,PickLeg leg) {
  const bool toStage=leg!=PickLeg::StageToBox;
  if(batch.abortFlag) {pause("operator_stop");return false;}
  // TODO：校准或释放未确认时先复核，空爪才可重校。持物不松爪，未确认投放不计数，不能直接停批。
  if(result.gripCalibrationFailed) {markStopped("grip_rebase_failed");return false;}
  if(result.releaseUnconfirmed) {markStopped("release_unconfirmed");return false;}
  if(result.liftFailed) {pause("z_lift_failed_holding_xy");return false;}
  // TODO：短时失联应等双轴反馈恢复后续跑当前阶段。基准确实丢失时禁止沿用旧坐标。
  if(gantryFault() && gantryFaultReason()==LostFeedback) {
    pause(calibrated()?"xy_feedback_unverified":"xy_reference_lost");
    return false;
  }
  const bool approachFailed=result.approachFailure==PickApproachFailure::PositionUnconfirmed;
  if((approachFailed || result.openingFailed || result.graspFailed) &&
     !result.openedAtDrop && !gripHolding() && batch.retries<C::pickRetryLimit) {
    ++batch.retries;
    if((result.openingFailed || result.graspFailed) && retryPoseSafe() && stationary() &&
       !recalibrateGrip(result.openingFailed?"inspection_open_failed":"grasp_failed")) {
      markStopped(batch.abortFlag?"operator_stop":"grip_rebase_failed");return false;
    }
    noticef("OMEGA RESET_RETRY stage=%s xy_home=0 try=%u",scanName(),unsigned(batch.retries));
    const bool stallRetry=leg!=PickLeg::TrayToStage && approachFailed && gantryFault() &&
                          (gantryFaultReason()==StallM1 || gantryFaultReason()==StallM2);
    if(!resetForRetry(leg,approachFailed))
      pause(batch.abortFlag?"operator_stop":(stallRetry?"inspection_stall_recovery_failed":"reinit_failed"));
    return false;
  }
  if(result.openingFailed) {pause("inspection_opening_failed");return false;}
  if(result.graspFailed) {pause("grasp_failed");return false;}
  if(approachFailed) {
    noticef("OMEGA SKIP_ITEM retries exhausted (%s); scanning again",
            gantryFault() && (gantryFaultReason()==StallM1 || gantryFaultReason()==StallM2)
            ?"stall":"xy_unconfirmed");
    // TODO：单件重试耗尽不能停批。检查恢复结果，复检台未清空时不能切回取新件。
    resetForRetry(leg,false);
    if(batch.abortFlag) {pause("operator_stop");return false;}
    batch.retries=0;
    scheduleScan(Scan::Tray,300);
    return false;
  }
  if(result.approachFailure==PickApproachFailure::Standby) {pause("pickup_at_standby");return false;}
  if(result.gripperPositionInvalid) {pause("gripper_position_invalid");return false;}
  if(result.destinationMoveFailed) {pause("destination_move_failed");return false;}
  if(result.stageLowerFailed) {pause("stage_lower_failed");return false;}
  if(result.stageLiftFailed) {pause("stage_lift_failed");return false;}
  if(!result.openedAtDrop) {pause(toStage?"transfer_not_released":"sort_pick_or_release_failed");return false;}
  if(result.gripperHomeFailed) {pause(toStage?"stage_retract_failed":"gripper_home_failed_after_drop");return false;}
  if(!result.gantryParked) {pause(toStage?"stage_clearance_incomplete":"park_incomplete");return false;}
  if(toStage) {
    if(!ensureInspectionOpening()) {pause(batch.abortFlag?"operator_stop":"inspection_opening_failed");return false;}
    noticef("STAGE KEEP_OPEN net=%ld",long(gripperSentNet()));
  } else if(!gripperAtWorkingBase()) {pause("gripper_not_at_base");return false;}
  if(gantryFault() || !stationary() || ServoDriver::pulseUs()>C::servoUpLimitUs) {
    pause("machine_not_ready_after_pick");return false;
  }
  return true;
}

void transferToInspection(const Vision::Target& target) {
  batch.currentObject.shape=target.shape;batch.currentObject.color=target.color;
  batch.currentObject.x10=target.x10;batch.currentObject.y10=target.y10;
  float x=0,y=0;
  if(!VisionGeometry::estimate(target,x,y)) {pause("invalid_tray_pixel");return;}
  const int16_t preOpenUs=C::pickPreOpenUs(x,y);
  const float xmax=toTenths(gantryCalibration().xMax)*0.1f;
  const float ymax=toTenths(gantryCalibration().yMax)*0.1f;
  const bool inside=VisionGeometry::clampToTravel(x,y,xmax,ymax);
  // 初次识别（Cam1 托盘）夹取范围：0<x<80 mm、0<y<145 mm；越界部分按边界值运动。
  if(x<0.0f) x=0.0f; else if(x>80.0f) x=80.0f;
  if(y<0.0f) y=0.0f; else if(y>145.0f) y=145.0f;
  const int32_t tx=min(gantryCalibration().xMax,toSteps(int16_t(x*10.0f+0.5f)));
  const int32_t ty=min(gantryCalibration().yMax,toSteps(int16_t(y*10.0f+0.5f)));
  motionLog().print("OMEGA TARGET seq=");motionLog().print(Vision::requestNumber());
  motionLog().print(" pixel=");motionLog().print(target.x10);motionLog().print(',');motionLog().print(target.y10);
  motionLog().print(" xy=");motionLog().print(x,1);motionLog().print(',');motionLog().print(y,1);
  motionLog().print(" inside=");motionLog().print(inside);
  motionLog().print(" quality=");motionLog().println(target.quality);
  if(!readyForXyMove()) {pause("machine_not_ready");return;}
  phase=Phase::Picking;
  if(gripHolding()) {pause("machine_not_ready");return;}
  if(!restoreEmptyGrip()) {
    markStopped(batch.abortFlag?"operator_stop":"grip_rebase_failed");return;
  }
  if(batch.abortFlag) {markStopped();return;}
  PickCompletion result;
  if(pickupTray(tx,ty,preOpenUs,result))
    placeOnStage(toSteps(C::stageXTenths),toSteps(C::stageYTenths),
                 toSteps(C::stageViewXTenths),toSteps(C::stageYTenths),result);
  if(confirmPick(result,PickLeg::TrayToStage)) {
    batch.retries=0;
    scheduleScan(Scan::Inspection);
  }
}

bool pickFromInspection(uint8_t boxNumber) {
  if(!readyForXyMove() || ServoDriver::contactPin()>=0 ||
     abs32(xSteps()-toSteps(C::stageViewXTenths))>toSteps(15) ||
     abs32(ySteps()-toSteps(C::stageYTenths))>toSteps(15)) {
    pause("inspection_pick_not_ready");return false;
  }
  phase=Phase::Picking;
  PickCompletion result;
  if(!ensureInspectionOpening()) result.openingFailed=true;
  else if(boxNumber>=1 && boxNumber<=C::omegaBoxCount &&
          pickupStage(toSteps(C::stageXTenths),toSteps(C::stageYTenths),result)) {
    motionLog().print("PICK box=");motionLog().print(boxNumber);
    const auto& route=C::omegaRoutes[boxNumber-1];
    batch.destinationX=toSteps(route.xTenths);
    batch.destinationY=toSteps(route.yTenths);
    if(placeInBox(batch.destinationX,batch.destinationY,result))
      returnStandby(toSteps(C::parkXTenths),toSteps(C::parkYTenths),result);
  }
  return confirmPick(result,PickLeg::StageToBox);
}

void skipEmptyInspection() {
  phase=Phase::Picking;

  // Cam2 高置信度空台：不向 Cam1 兜底核对/忽略，直接回托盘重新取。
  // 只有识别超时/不稳仍未决时才在 Inspection 分支按 Cam1 分类兜底。
  notice("OMEGA SKIP_EMPTY inspection; cam2=empty; rescan tray in place");
  batch.currentObject.shape=batch.currentObject.color=0;
  batch.pendingCode=0;
  batch.retries=batch.emptyCount=0;
  batch.targetValid=false;
  if(!retryPoseSafe() || !readyForXyMove()) {
    pause(batch.abortFlag?"operator_stop":"empty_stage_pose");return;
  }
  if(!gripperAtWorkingBase() && !openGripperToBase(true) &&
     (batch.abortFlag || !homeGripperAfterDrop())) {
    pause(batch.abortFlag?"operator_stop":"empty_stage_retract_failed");return;
  }
  if(batch.abortFlag || !gripperAtWorkingBase()) {
    pause(batch.abortFlag?"operator_stop":"gripper_not_at_base");return;
  }
  scheduleScan(Scan::Tray);
}

void sortInspected(const Vision::Target& target) {
  // 分盒不再使用固定物体→固定盒：按本批首次识别到的颜色+形状顺序分配盒号
  // （第一种→1号盒，第二种新类型→2号盒，…；同类型的后续件仍回同一盒）。
  if(target.color<1 || target.color>6 || target.shape<1 || target.shape>9) {
    pause("inspection_pair_unmapped");return;
  }
  // 与 camera.cpp::groupFor 一致：形状优先，形状内按 6 颜色；typeIndex 0..53。
  const uint8_t typeIndex=uint8_t((target.shape-1)*6+(target.color-1));
  uint8_t boxNumber=batch.typeBox[typeIndex];
  if(!boxNumber) {
    if(batch.nextTypeBox>C::omegaBoxCount) {pause("inspection_pair_unmapped");return;}
    boxNumber=batch.nextTypeBox++;
    batch.typeBox[typeIndex]=boxNumber;
    noticef("OMEGA BOX_ASSIGN shape=%u color=%u box=%u",
            unsigned(target.shape),unsigned(target.color),unsigned(boxNumber));
  }
  const uint8_t index=uint8_t(boxNumber-1);
  noticef("OMEGA INSPECT seq=%u shape=%u color=%u quality=%u box=%u",
          unsigned(Vision::requestNumber(Channel::Inspection)),unsigned(target.shape),
          unsigned(target.color),unsigned(target.quality),unsigned(boxNumber));
  if(batch.boxCount[index]>=C::omegaExpectedPerBox)
    noticef("OMEGA WARN box=%u already placed=%u",unsigned(boxNumber),unsigned(batch.boxCount[index]));
  phase=Phase::Picking;
  previewRoute(boxNumber,uint8_t(typeIndex+1));
  noticef("OMEGA SETTLE %ums before %s",unsigned(C::inspectionSettleMs),
          boxNumber==C::omegaPushBox?"pushing box 5":"going back to the stage");
  serviceWhileWaiting(C::inspectionSettleMs);
  if(batch.abortFlag) {pause("operator_stop");return;}
  if(boxNumber==C::omegaPushBox) {
    noticef("OMEGA PUSH box=%u",unsigned(boxNumber));
    if(!pushFromInspection(toSteps(C::box5PushStartXTenths),
                           toSteps(C::box5PushYTenths),
                           toSteps(C::box5PushEndXTenths))) {
      batch.pendingCode=0;
      if(batch.abortFlag) {pause("operator_stop");return;}
      // 不停机规则：5号推入失败走统一恢复流程，不直接 markStopped；
      // 本次推入失败不累计触发连续恢复上限。
      batch.recoverStreak=0;
      pause("box5_push_failed");
      return;
    }
  } else if(!pickFromInspection(boxNumber)) {
    batch.pendingCode=0;return;
  }
  ++batch.boxCount[index];
  recordPlacement();
  batch.emptyCount=batch.retries=0;
  const bool inspectionDone=target.camera==1 || Vision::complete(0,Channel::Inspection);
  const bool trayDone=Vision::complete(0,Channel::Tray);
  // 投放已记账，回执失败只能补通信，不能重复投放、重复计数或停批。
  if(!inspectionDone || !trayDone) {pause("camera_result_failed");return;}
  motionLog().print("OMEGA PLACED count=");motionLog().println(batch.placed);
  if(batch.singleItem || batch.placed>=C::omegaBatchSize) {
    phase=Phase::Done;
    Lighting::endVisionLighting();
    motionLog().print("OMEGA DONE total=");motionLog().println(batch.placed);
    return;
  }
  scheduleScan(Scan::EmptyInspection);
}
}

bool active() {
  return phase==Phase::Parking || phase==Phase::Request || phase==Phase::Lighting ||
         phase==Phase::Waiting || phase==Phase::Picking;
}
bool abortRequested() {return active() && batch.abortFlag;}
uint8_t phaseNumber() {return uint8_t(phase);}
uint16_t placedCount() {return batch.placed;}
const char* failureReason() {return batch.failure;}
uint16_t realCell(uint8_t cell) {
  const uint8_t row=cell/4, col=cell%4;
  const uint32_t total=uint32_t(batch.placed)+(batch.pendingCode?1U:0U);
  if(row>=3 || row>=total) return 0;
  const uint32_t serial=(total>3?total-3:0)+row+1;
  const bool pending=serial>batch.placed;
  if(col==1 || col==2) {
    // UI 的名称/图片按“本件实际类型”取图标，不能用动态分到的盒号（盒号不再对应固定类型）。
    if(pending) return batch.pendingType;
    return batch.recentType[serial-1-(batch.placed>3?batch.placed-3:0)];
  }
  if(col==3 && pending) return 0;
  return uint16_t(serial);
}
void setTravelTarget(int32_t x,int32_t y) {batch.targetX=x;batch.targetY=y;batch.targetValid=true;}
bool travelTarget(int32_t& x,int32_t& y) {x=batch.targetX;y=batch.targetY;return batch.targetValid;}
void stop() {
  if(!active() || batch.abortFlag) return;
  batch.abortFlag=true;
  stopRequestedAt=millis();
  stopZMotion();
  if(Homing::xyStage()!=HomeIdle) stopHoming(false,NoFault,"operator stop");
  else stopMotion();
  if(phase==Phase::Parking || phase==Phase::Picking) {
    motionLog().println("OMEGA stop requested; waiting for current stage to unwind");return;
  }
  pause("operator_stop");
}
void printStatus(Print &out) {
  const char *names[]={"IDLE","PARKING","REQUEST","LIGHTING","WAITING","PICKING","PAUSED","DONE"};
  out.print("OMEGA state=");out.print(names[uint8_t(phase)]);
  out.print(" scan=");out.print(scanName());
  out.print(" placed=");out.print(batch.placed);
  for(uint8_t i=0;i<C::omegaBoxCount;++i) {
    out.print(" box");out.print(i+1);out.print('=');out.print(batch.boxCount[i]);
  }
  out.print(" empty=");out.print(batch.emptyCount);
  out.print(" retry=");out.print(batch.sceneRetries);
  out.print(" pick_retry=");out.print(batch.retries);
  out.print(" reason=");out.println(batch.failure);
}
bool command(const char *line) {
  if(strcmp(line,"omega clear")==0) {
    if(active()) {motionLog().println("ERR omega already running");return true;}
    clearBatch();phase=Phase::Idle;Lighting::endVisionLighting();
    motionLog().println("OMEGA count cleared");return true;
  }
  if(strcmp(line,"omega")==0 || strcmp(line,"omega once")==0) {
    start(strcmp(line,"omega once")==0);return true;
  }
  return false;
}
void service() {
  const Channel channel=cameraChannel();
  if(batch.abortFlag && (phase==Phase::Parking || phase==Phase::Picking) &&
     millis()-stopRequestedAt>C::omegaStopForceMs) {
    stopZMotion();stopMotion();
    motionLog().println("OMEGA stop timeout; forcing PAUSED");
    stopRequestedAt=0;
    pause("operator_stop_forced");
    return;
  }
  if(phase==Phase::Request || phase==Phase::Lighting) {
    if(int32_t(millis()-nextRequestAt)<0) return;
    if(batch.abortFlag) {pause("operator_stop");return;}
    if(!readyForXyMove()) {
      if(gantryMotion().running || gantryMotion().stopping) return;
      if(Homing::xyStage()!=HomeIdle) return;
      if(!calibrated()) {markStopped("xy_reference_lost");return;}
      if(gantryFault()) {
        if(!retryPoseSafe() || !clearApproachFaultInPlace()) {
          // TODO：一次清障未确认不能终止 Omega。保持停稳并重新核验双轴，禁止盲发位移。
          markStopped(batch.abortFlag?"operator_stop":"xy_fault_unverified");
          return;
        }
        nextRequestAt=millis()+300;
        return;
      }
      pause("machine_not_ready");return;
    }
    if(phase==Phase::Request) {
      if(channel==Channel::Tray) Lighting::trayLight();
      else Lighting::setCam2Light(true);
      nextRequestAt=millis()+C::cameraLightSettleMs;phase=Phase::Lighting;return;
    }
    Vision::requestFresh(channel);
    requestedAt=lastCameraProgress=millis();
    cameraProgress=Vision::eventCount();phase=Phase::Waiting;
    noticef("OMEGA REQUEST stage=%s cam=%u seq=%u",scanName(),
            channel==Channel::Tray?1U:2U,unsigned(Vision::requestNumber(channel)));
    return;
  }
  if(phase!=Phase::Waiting) return;
  Vision::Target target;
  if(Vision::selected(target,channel)) {
    if(scan==Scan::EmptyInspection) {
      // TODO：复检台疑似有物应自动复查并处理台上物块，不能停批或继续叠放。
      markStopped("inspection_platform_occupied");
      return;
    }
    else if(scan==Scan::Tray) transferToInspection(target);
    else sortInspected(target);
    return;
  }
  const uint8_t scene=Vision::sceneStatus(channel);
  if(scene==2) {
    if(scan==Scan::Inspection) {skipEmptyInspection();return;}
    if(scan==Scan::EmptyInspection) {
      scheduleScan(Scan::Tray);return;
    }
    if(scan==Scan::Tray) {
      ++batch.emptyCount;
      motionLog().print("OMEGA EMPTY consecutive=");motionLog().println(batch.emptyCount);
      if(batch.emptyCount>=3) {
        phase=Phase::Done;Lighting::endVisionLighting();motionLog().print("OMEGA DONE total=");motionLog().println(batch.placed);
      } else scheduleScan(Scan::Tray,500);
      return;
    }
  }
  const uint32_t now=millis();
  if(cameraProgress!=Vision::eventCount()) {
    cameraProgress=Vision::eventCount();lastCameraProgress=now;
  }
  const bool silent=scene==0 && now-requestedAt>=C::cameraSilentRetryMs && now-lastCameraProgress>=C::cameraSilentAgeMs;
  if(silent && batch.sceneRetries<C::cameraMaxSceneRetries) {
    ++batch.sceneRetries;
    Vision::requestFresh(channel);
    requestedAt=lastCameraProgress=millis();
    cameraProgress=Vision::eventCount();
    noticef("OMEGA RETRY_SILENT stage=%s seq=%u n=%u",scanName(),
            unsigned(Vision::requestNumber(channel)),unsigned(batch.sceneRetries));
    return;
  }
  const bool timedOut=now-requestedAt>(scan==Scan::Tray?C::cameraSceneTimeoutMs:C::cameraInspectTimeoutMs);
  if(scene!=3 && !timedOut) return;
  if(scan==Scan::Tray) batch.emptyCount=0;

  const bool keepLooking=scan==Scan::Inspection && scene==3 &&
                         int32_t(inspectionDeadline-millis())>0;
  // 超时或识别不稳可恢复，重试耗尽也不能让整批停机，不能把通信失败计为空盘。
  if(batch.sceneRetries<C::cameraMaxSceneRetries || keepLooking) {
    ++batch.sceneRetries;
    noticef("OMEGA RETRY stage=%s scene=%u n=%u%s",scanName(),unsigned(scene),
            unsigned(batch.sceneRetries),keepLooking?" (keep looking)":"");
    phase=Phase::Request;nextRequestAt=millis()+C::cameraRetryGapMs;
  } else if(scan==Scan::Tray) pause(scene==3?"vision_unstable":"camera_timeout");
  else if(scan==Scan::EmptyInspection) {
    notice("OMEGA WARN platform preflight inconclusive; continuing to tray");
    scheduleScan(Scan::Tray);
  }
  else {
    noticef("OMEGA WARN inspection still scene=%u after %ums",
            unsigned(scene),unsigned(C::inspectionSearchBudgetMs));
    if(batch.currentObject.shape) {
      Vision::Target fallback{};
      fallback.camera=1;fallback.shape=batch.currentObject.shape;fallback.color=batch.currentObject.color;
      noticef("OMEGA FALLBACK shape=%u color=%u (from cam1)",
              unsigned(batch.currentObject.shape),unsigned(batch.currentObject.color));
      sortInspected(fallback);
      return;
    }
    scheduleScan(Scan::Tray,500);
  }
}

void begin() {
  Runtime::setQueries(
      []() {return Competition::active();},
      []() {return Competition::abortRequested();},
      []() {return Startup::stopped();},
      []() {return Startup::busy();});
  Runtime::setRecoveryQuery([]() {return Recovery::pending();});
  Runtime::setTravelTargetSetter([](int32_t x,int32_t y) {Competition::setTravelTarget(x,y);});
  Startup::setCompetitionHandlers([]() {Competition::stop();}, []() {Competition::command("omega");});
  // 比赛版不注册状态打印：printStatus(Print&) 及其全部格式化字符串随引用消失。
  if constexpr(C::hostFeedback)
    setCompetitionHandlers(Competition::command,Competition::printStatus,Competition::travelTarget);
  else
    setCompetitionHandlers(Competition::command,nullptr,Competition::travelTarget);
  RealUI::setCellProvider(Competition::realCell);
  RealUI::setStopHandler([]() {Startup::stop();});
}
}

void reportResetCause() {
  const char* cause="unknown";
  if(__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) cause="POR clean power-on";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) cause="BOR brown-out";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) cause="reset pin";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) cause="software reset";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_IWDG1RST)) cause="watchdog";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_WWDG1RST)) cause="window watchdog";
  else if(__HAL_RCC_GET_FLAG(RCC_FLAG_LPWR1RST)) cause="low-power reset";
  __HAL_RCC_CLEAR_RESET_FLAGS();
  Startup::setResetCause(cause);
  noticef("BOOT reset_cause=%s",cause);
}

void setup() {
  gantrySetLimits(toSteps(C::defaultXMaxTenths),toSteps(C::defaultYMaxTenths));
  Display::begin();
  Zdt::begin();
  const bool crc8Ok=Zdt::ensureCrc8();
  requestGripperBoot();
  ServoDriver::begin(C::servoStartUs);
  ServoDriver::beginContact();
  CameraLink::begin();
  Vision::begin();
  Usb::setLineHandler(usbCommand);
  Usb::begin();
  Lighting::begin();
  RealUI::begin();
  registerDriverHandlers();
  registerGripperDriverHandlers();
  Competition::begin();
  reportResetCause();
  reportConfig();
  gantrySetStatus(Error);
  Startup::begin();
  if(!crc8Ok) {
    noticef("INIT failed=crc8; rebooting");
    // 开机 CRC8 配置经重试仍失败：软复位 MCU 再试，不停在 STOP 等人工处理。
#if defined(ARDUINO)
    if constexpr(C::hostFeedback) Serial.flush();
#endif
    delay(50);
    NVIC_SystemReset();
  }
  updateStatus();refreshUi();
}

void serviceDevices() {
  Display::service();
  for(Axis& a:Zdt::axes()) Zdt::serviceAxis(a);
  serviceQueries();
  serviceGripperBoot();
  Zdt::serviceGripperRx();
  CameraLink::service();
  serviceCameraProbe();
}

void handleStop() {
  RealUI::serviceInput();
}

void handleCommands() {
  Usb::service();
}

void serviceApplications() {
  serviceGripperMotion();
  Homing::service();
  serviceMotion();
  Recovery::service();
  serviceUi();
}

void loop() {
  serviceDevices();
  handleStop();
  handleCommands();
  serviceApplications();
  Startup::service();
  serviceDeferred();
  if(Startup::ready() || Competition::active()) Competition::service();
  static uint32_t lastWatchMs=0;
  if constexpr(C::hostFeedback) {   // watch 周期输出仅调试版
    if(watchInterval() && Serial.availableForWrite()>64 &&
       millis()-lastWatchMs>=watchInterval()) {
      lastWatchMs=millis();printStatus();
    }
    serviceDiagnostics();
  }
  static uint32_t nextSyncMs=2000;
  if(int32_t(millis()-nextSyncMs)>=0) {
    if(!gantryFault() && !gantryMotion().running && !gantryMotion().stopping) updateStatus();
    refreshUi();nextSyncMs=millis()+2000;
  }
}
