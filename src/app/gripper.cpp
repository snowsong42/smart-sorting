#include "config.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "common/logger.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"

namespace {
struct GripMotion {
  bool running=false;
  uint32_t startedMs=0;
  int32_t startPosition=0;
};

bool zeroValidState=false;
bool baseKnownState=false;
bool holdingState=false;
int32_t sentNetState=0;
uint32_t readyMsState=0;
int32_t baseRawState=0;
int32_t minPulsesState=C::gripClosedNetPulses;
int32_t maxPulsesState=C::gripOpenNetPulses;
uint16_t currentOverrideState=0,holdOverrideState=0,currentSetState=0;
bool gestureRunningState=false;
uint8_t bootStepState=0;
uint32_t bootAtMsState=0;
GripMotion gripMotionState;
}

void stopGripper() {
  cancelGripperHome();
  if(!gripHomeInProgress()) gestureRunningState=false;
  releaseGripHold();
  requestStripRestore();
  Zdt::stopGripper();
  if(gripMotionState.running) {
    gripMotionState.running=false;zeroValidState=false;
  }
  readyMsState=millis()+300;
}

bool readGripFollowingPulses(int32_t& pulses,uint32_t since) {
  pulses=0;
  if(!Zdt::gripper().errorMs || int32_t(Zdt::gripper().errorMs-since)<=0 ||
     millis()-Zdt::gripper().errorMs>C::freshMs) return false;
  const int32_t measured=roundDiv(int64_t(Zdt::gripper().positionError)*C::pulsesPerRev,C::encoderPerRev);
  const int32_t estimated=sentNetState-measured;
  if(estimated<-C::gripStrokePulses || estimated>C::gripStrokePulses) {
    noticef("GRIP_FOLLOW_REJECT cmd=%ld follow=%ld",long(sentNetState),long(measured));
    return false;
  }
  pulses=measured;
  return true;
}

int32_t gripMeterFull() {
  return int32_t(gripCloseMaNow())*90/100;
}

int32_t inspectionOpeningPulses() {
  return min<int32_t>(maxPulsesState+C::stagePickOpenExtraPulses,
                      minPulsesState+C::gripStrokePulses);
}

bool gripNetSane() {
  const int32_t limit=C::gripStrokePulses;
  return sentNetState>=-limit && sentNetState<=limit;
}

bool gripPreOpenToMax() {
  if(Runtime::aborted()) return false;
  if(!baseKnownState) return false;
  if(gripMotionState.running || !syncGripNet()) return false;
  const int32_t target=maxPulsesState;
  if(sentNetState>=target) {
    noticef("GRIP_PREOPEN already at net=%ld (target %ld)",long(sentNetState),long(target));
    return true;
  }
  gestureRunningState=true;
  uint8_t steps=0;
  bool ok=false;
  while(sentNetState<target && steps<6) {
    if(Runtime::aborted()) break;
    const int32_t left=target-sentNetState;
    const uint16_t step=uint16_t(left<int32_t(C::gripOpenChunkPulses)
                                 ?left:int32_t(C::gripOpenChunkPulses));
    if(!waitGripperReady()) break;
    const GripStepObserved s=gripperStepObserve(true,step,C::gripOpenSpeedRpm);
    ++steps;
    if(!s.sent) break;
    if(s.travel<C::gripStepMovedCounts) break;
    ok=true;
    Lighting::setMeter(s.ma?s.ma:gripHoldMaNow(),gripMeterFull(),12);
  }
  gestureRunningState=false;
  if(Runtime::aborted()) return false;
  noticef("GRIP_PREOPEN target=%ld net=%ld steps=%u ok=%u",
          long(target),long(sentNetState),unsigned(steps),ok?1U:0U);
  return ok;
}

bool moveGripperCount(bool up,uint16_t count) {
  if(!baseKnownState || !syncGripNet()) {
    noticef("GRIP_NET_INSANE net=%ld; jog refused, confirm position then 'grip base'",
            long(sentNetState));
    return false;
  }
  if(int32_t(millis()-readyMsState)<0 || count==0 || gripMotionState.running ||
     gestureRunningState || gantryMotion().running || gantryMotion().stopping) return false;
  uint16_t step=count;
  if(baseKnownState) {
    const int32_t limit=up?maxPulsesState:minPulsesState;
    const int32_t room=up?limit-sentNetState:sentNetState-limit;
    if(room<=0) {
      noticef("GRIP_LIMIT jog %s refused: net=%ld at the %s limit %ld",
              up?"up":"down",long(sentNetState),up?"open":"closed",long(limit));
      return false;
    }
    if(int32_t(step)>room) {
      step=uint16_t(room);
      noticef("GRIP_LIMIT jog clamped to %u pulses (room %ld)",unsigned(step),long(room));
    }
  }
  Zdt::sendGripperMoveFrame(up?C::gripperUpReverse:!C::gripperUpReverse,
                            step,C::gripperSpeedRpm);
  sentNetState+=up?int32_t(step):-int32_t(step);
  gripMotionState.running=true;gripMotionState.startedMs=millis();
  gripMotionState.startPosition=Zdt::gripper().position;
  readyMsState=millis()+400;
  refreshUi();
  return true;
}

bool gripGoto(int32_t target,bool allowExtra) {
  auto refusedReason=[]()->const char* {
    if(!baseKnownState) return "base";
    if(gripMotionState.running) return "grip_motion";
    if(gestureRunningState) return "gesture";
    if(gantryMotion().running) return "gantry_running";
    if(gantryMotion().stopping) return "gantry_stopping";
    if(Homing::xyStage()!=HomeIdle) return "homing";
    if(int32_t(millis()-readyMsState)<0) return "ready_wait";
    if(!Zdt::gripper().positionMs || millis()-Zdt::gripper().positionMs>C::freshMs)
      return "position_feedback";
    if(!Zdt::gripper().flagsMs || millis()-Zdt::gripper().flagsMs>C::freshMs)
      return "flags_feedback";
    return nullptr;
  };
  // 夹爪/龙门瞬时忙或反馈暂时旧，先保夹原地等它恢复（最多 3 秒）再判失败；
  // 期间主动刷夹爪位置/标志反馈，操作者 stop 仍然优先。
  const uint32_t waitStart=millis();
  uint32_t nextRefreshMs=waitStart;
  for(;;) {
    const char* why=refusedReason();
    if(!why) break;
    if(millis()-waitStart>=3000 || Runtime::aborted()) {
      motionLog().print("GRIP_GOTO refused: ");
      motionLog().print(why);
      motionLog().println(" (base/feedback not ready or motion busy)");
      return false;
    }
    if(int32_t(millis()-nextRefreshMs)>=0) {
      Zdt::queryGripper(0x36);
      Zdt::queryGripper(0x3A);
      nextRefreshMs=millis()+60;
    }
    serviceAll();
    delay(1);
  }
  const int32_t maxTarget=allowExtra?inspectionOpeningPulses():maxPulsesState;
  if(target<minPulsesState || target>maxTarget) {
    motionLog().print("GRIP_GOTO refused: target outside limits ");
    motionLog().print(minPulsesState);motionLog().print("..");motionLog().println(maxTarget);
    return false;
  }
  releaseGripHold();
  gripRecoverDrive();
  gestureRunningState=true;
  const int32_t targetRaw=baseRawState+
    roundDiv(int64_t(target)*C::encoderPerRev,C::pulsesPerRev);
  const bool reached=moveGripToRaw(targetRaw,C::gripperSpeedRpm);
  gestureRunningState=false;
  syncGripNet();
  if(!reached) stopGripper();
  motionLog().print(reached?"GRIP_GOTO done net=":"GRIP_GOTO incomplete net=");
  motionLog().println(sentNetState);
  refreshUi();
  return reached;
}

void serviceGripperMotion() {
  if(gestureRunningState) return;
  Zdt::serviceGripperQueries(gripMotionState.running);
  if(!gripMotionState.running) return;
  const bool good=Zdt::gripper().positionMs>gripMotionState.startedMs &&
    Zdt::gripper().flagsMs>gripMotionState.startedMs &&
    Zdt::gripper().speedMs>gripMotionState.startedMs && Zdt::gripper().speedNowRpm==0 &&
    (Zdt::gripper().flags&0x02) && !(Zdt::gripper().flags&0x0C) &&
    Zdt::gripper().position!=gripMotionState.startPosition &&
    millis()-gripMotionState.startedMs>=450;
  if(good) {
    gripMotionState.running=false;
    if(baseKnownState)
      sentNetState=roundDiv((int64_t(Zdt::gripper().position)-baseRawState)*C::pulsesPerRev,C::encoderPerRev);
    refreshUi();
    return;
  }
  if(millis()-gripMotionState.startedMs>6000) {
    gripMotionState.running=false;
    zeroValidState=false;
    motionLog().println("GRIP feedback incomplete; GRIP_NET stays nominal");
    refreshUi();
  }
}

void releaseGripHold() {
  if(!holdingState) return;
  holdingState=false;
  Zdt::clearGripperFault();
  gripWait(20);
  readyMsState=millis()+300;
}

void requestGripperBoot() {
  bootStepState=1;
  bootAtMsState=millis();
  readyMsState=millis()+1200;
}

void serviceGripperBoot() {
  if(!bootStepState || int32_t(millis()-bootAtMsState)<0) return;
  if(bootStepState==1) {
    Zdt::stopGripper(true);
    bootStepState=2;bootAtMsState=millis()+20;
  } else if(bootStepState==2) {
    Zdt::clearGripperFault(true);
    bootStepState=3;bootAtMsState=millis()+20;
  } else if(bootStepState==3) {
    Zdt::sendGripperCurrent(gripCloseMaNow());
    currentSetState=gripCloseMaNow();
    bootStepState=4;bootAtMsState=millis()+1000;
  } else {
    bootStepState=0;
    noticef("GRIP_BOOT stop clear limit=%umA",unsigned(gripCloseMaNow()));
  }
}

void gripIdle(uint32_t ms) {
  const uint32_t start=millis();
  while(millis()-start<ms) {serviceAll();delay(1);}
}

uint16_t gripCloseMaNow() {
  return currentOverrideState?currentOverrideState:C::gripCloseCurrentMa;
}
uint16_t gripHoldMaNow() {
  if(holdOverrideState) return holdOverrideState;
  const uint16_t hold=C::gripHoldCurrentMa;
  return (currentOverrideState && currentOverrideState<hold)?currentOverrideState:hold;
}

void gripRecoverDrive() {
  if(Runtime::aborted()) return;
  uint32_t ackBefore=Zdt::gripper().ackCount;
  const uint16_t wantMa=gripCloseMaNow();
  if(currentSetState!=wantMa) {
    Zdt::sendGripperCurrent(wantMa);
    currentSetState=wantMa;
    gripWait(80);
  }
  if(Runtime::aborted()) return;
  ackBefore=Zdt::gripper().ackCount;
  Zdt::clearGripperFault();
  gripWait(60);
  if(Runtime::aborted()) return;
  const bool clearAck=Zdt::gripper().ackCount!=ackBefore;
  const uint8_t clearResult=Zdt::gripper().lastResult;
  ackBefore=Zdt::gripper().ackCount;
  Zdt::enableGripper();
  gripWait(60);
  const bool enableAck=Zdt::gripper().ackCount!=ackBefore;
  noticef("GRIP_RECOVER clear=%s0x%X enable=%s0x%X limit=%umA",
          clearAck?"":"none ",unsigned(clearResult),
          enableAck?"":"none ",unsigned(Zdt::gripper().lastResult),
          unsigned(gripCloseMaNow()));
  gripIdle(C::gripBusIdleMs);
}

GripStepObserved gripperStepObserve(bool up,uint16_t pulses,uint16_t speed,bool sampleCurrent,bool retry) {
  GripStepObserved r{};
  const int32_t startPos=Zdt::gripper().position;
  const uint32_t ackBefore=Zdt::gripper().ackCount;
  const uint32_t t0=millis();
  const bool reverse=up?C::gripperUpReverse:!C::gripperUpReverse;
  gripIdle(C::gripBusIdleMs);
  for(uint8_t attempt=0;attempt<(retry?C::gripSendTries:1);++attempt) {
    if(gripActionAborted()) break;
    if(gripMotionState.running || gantryMotion().stopping ||
       int32_t(millis()-readyMsState)<0) break;
    Zdt::sendGripperMoveFrame(reverse,pulses,speed);
    ++r.tries;
    if(r.tries==1) {
      sentNetState+=up?int32_t(pulses):-int32_t(pulses);
      readyMsState=millis()+400;
    }
    gripIdle(20);
    const uint32_t flagsBefore=Zdt::gripper().flagsMs;
    Zdt::queryGripper(0x3A);
    const uint32_t probeStart=millis();
    bool fresh=false;
    while(millis()-probeStart<C::gripAckWaitMs) {
      Display::service();Usb::service();
      if(gripActionAborted()) break;
      Zdt::serviceGripperRx();
      if(Zdt::gripper().flagsMs!=flagsBefore) {fresh=true;break;}
      delay(1);
    }
    if(fresh && !(Zdt::gripper().flags&0x02)) {r.accepted=true;break;}
    if(attempt+1<C::gripSendTries) gripIdle(C::gripBusIdleMs);
  }
  r.sent=r.tries>0;
  if(!r.sent) return r;
  uint32_t nextPollMs=millis();
  uint8_t pollIndex=0;
  int32_t lastPos=startPos;
  uint32_t lastChangeMs=millis();
  bool seen=false;
  while(millis()-t0<C::gripStepObserveMs) {
    serviceAll();
    if(gripActionAborted()) break;
    if(int32_t(millis()-nextPollMs)>=0) {
      static const uint8_t codes[4]={0x36,0x3A,0x36,0x37};
      Zdt::queryGripper(codes[(pollIndex++)&3]);
      nextPollMs=millis()+C::gripPollMs;
    }
    if(!r.acked && Zdt::gripper().ackCount!=ackBefore) {r.acked=true;r.result=Zdt::gripper().lastResult;}
    if(Zdt::gripper().position!=lastPos) {
      lastPos=Zdt::gripper().position;
      lastChangeMs=millis();
      if(abs32(Zdt::gripper().position-startPos)>=C::gripStepMovedCounts) seen=true;
    }
    if(seen && millis()-lastChangeMs>=C::gripStepSettleMs) break;
    delay(1);
  }
  const int32_t delta=Zdt::gripper().position-startPos;
  r.travel=up?delta:-delta;
  r.ms=millis()-t0;
  if(sampleCurrent || r.travel<C::gripStepMovedCounts) {
    const int32_t untilNextPoll=int32_t(nextPollMs-millis());
    if(sampleCurrent && untilNextPoll>0) gripWait(uint32_t(untilNextPoll));
    const uint32_t currentMsBefore=Zdt::gripper().currentMs;
    Zdt::queryGripper(0x27);
    const uint32_t ampStart=millis();
    while(millis()-ampStart<C::gripAckWaitMs) {
      Zdt::serviceGripperRx();
      if(Zdt::gripper().currentMs!=currentMsBefore) break;
      delay(1);
    }
    r.currentFresh=Zdt::gripper().currentMs!=currentMsBefore;
    r.ma=r.currentFresh?Zdt::gripper().phaseCurrentMa:0;
  }
  return r;
}

bool gripCloseUntilStall() {
  if(!gripNetSane()) {
    noticef("GRIP_NET_INSANE net=%ld; squeeze refused, confirm position then 'grip base'",
            long(sentNetState));
    return false;
  }
  if(gantryMotion().running || gantryMotion().stopping || gripMotionState.running) {
    notice("GRIP_REFUSED XY or gripper busy");
    return false;
  }
  if(!Zdt::gripper().positionMs || millis()-Zdt::gripper().positionMs>C::freshMs) {
    for(uint8_t attempt=0;attempt<2;++attempt) {
      Zdt::queryGripper(0x36);
      gripWait(250);
      if(Zdt::gripper().positionMs && millis()-Zdt::gripper().positionMs<=C::freshMs) break;
    }
  }
  if(!Zdt::gripper().positionMs || millis()-Zdt::gripper().positionMs>C::freshMs) {
    notice("GRIP_REFUSED no gripper feedback");
    return false;
  }
  if(int32_t(millis()-readyMsState)<0) {
    notice("GRIP_REFUSED not ready");
    return false;
  }
  releaseGripHold();
  gripRecoverDrive();
  if(Runtime::aborted()) return false;
  {
    Zdt::queryGripper(0x3A);
    gripWait(60);
  }
  noticef("GRIP_SQUEEZE limit=%umA hold=%umA dir=close pos=%ld flags=0x%X step=%lu rpm=%u",
          unsigned(gripCloseMaNow()),unsigned(gripHoldMaNow()),long(Zdt::gripper().position),
          unsigned(Zdt::gripper().flags),static_cast<unsigned long>(C::gripCoarseChunkPulses),
          unsigned(C::gripCloseSpeedRpm));
  if(!syncGripNet() || Runtime::aborted()) return false;
  gestureRunningState=true;
  const bool showClosingCurrent=Runtime::active();
  if(showClosingCurrent) Lighting::setMeter(0,gripMeterFull(),12,true);
  const int32_t netBefore=sentNetState;
  const int32_t closeStartRaw=Zdt::gripper().position;
  const uint32_t t0=millis();
  int32_t travelled=0;
  uint16_t stepCount=0,holdMa=0;
  uint8_t silentSteps=0,stillSamples=0;
  int32_t overPush=0;
  uint32_t peakMa=0;
  bool moved=false,stalled=false,anyAccepted=false,hitLimit=false,atJawsShut=false;
  const char* why="timeout";
  while(millis()-t0<C::gripSqueezeTimeoutMs) {
    if(Runtime::aborted()) break;
    const int32_t donePulses=roundDiv(int64_t(travelled)*C::pulsesPerRev,C::encoderPerRev);
    const int32_t netObs=netBefore-donePulses;
    int32_t room=min(netObs,sentNetState)-minPulsesState;
    if(room<=0) {
      const bool pushForRed=int32_t(peakMa)<gripMeterFull() &&
                            overPush<C::gripForceOvertravelPulses;
      if(!pushForRed) {hitLimit=true;stalled=true;why="travel limit";break;}
      room=min(C::gripForcePushPulses,C::gripForceOvertravelPulses-overPush);
      overPush+=room;
    }
    const bool coarse=room>C::gripFinePulses;
    const uint16_t chunk=coarse?C::gripCoarseChunkPulses:C::gripChunkPulses;
    const uint16_t step=uint16_t(min<int32_t>(room,chunk));
    const uint16_t stepSpeed=coarse?C::gripCloseSpeedRpm:C::gripFineSpeedRpm;
    if(!waitGripperReady()) break;
    const uint32_t repliesBefore=Zdt::gripper().positionReplies;
    const GripStepObserved s=gripperStepObserve(false,step,stepSpeed,showClosingCurrent);
    if(s.sent) ++stepCount;
    if(!s.sent) {stalled=true;why="step refused";break;}
    if(s.accepted) anyAccepted=true;
    const bool stepMoved=s.travel>=C::gripStepMovedCounts;
    if(showClosingCurrent) {
      if(s.currentFresh) {
        holdMa=s.ma;
        Lighting::setMeter(holdMa,gripMeterFull(),12,true);
      }
    } else {
      if(s.ma) holdMa=s.ma;
      Lighting::setMeter(holdMa,gripMeterFull(),12);
    }
    if(holdMa>peakMa) peakMa=holdMa;
    if(!stepMoved || s.tries>1)
      noticef("GRIP_STEP n=%u travel=%ld ms=%lu pos=%ld err=%ld flags=0x%X tries=%u "
              "accepted=%u ack=%s0x%X ma=%u",
              unsigned(stepCount),long(s.travel),static_cast<unsigned long>(s.ms),
              long(Zdt::gripper().position),long(Zdt::gripper().positionError),unsigned(Zdt::gripper().flags),
              unsigned(s.tries),s.accepted?1U:0U,s.acked?"":"none ",unsigned(s.result),
              unsigned(holdMa));
    if(stepMoved) {
      travelled+=s.travel;
      if(travelled>=C::gripMinTravelCounts) moved=true;
      silentSteps=0;
      const int32_t done=roundDiv(int64_t(travelled)*C::pulsesPerRev,C::encoderPerRev);
      if(netBefore-done<=minPulsesState+C::gripNearClosedMarginPulses) atJawsShut=true;
    } else if(++silentSteps==C::gripSilentSteps) {
      notice("GRIP low travel across consecutive steps");
    }
    if(int32_t(peakMa)>=gripMeterFull()) {stalled=true;why="red";break;}
    if(showClosingCurrent && travelled==0 && Zdt::gripper().positionReplies!=repliesBefore &&
       abs32(Zdt::gripper().position-closeStartRaw)<C::gripStepMovedCounts &&
       s.currentFresh && peakMa<C::gripPickNoTravelMa && !(Zdt::gripper().flags&0x0C)) {
      if(++stillSamples>=2) {
        noticef("GRIP_NO_TRAVEL close raw=%ld peak=%umA; lift and recalibrate",
                long(Zdt::gripper().position),unsigned(peakMa));
        gestureRunningState=false;
        stopGripper();
        return false;
      }
    } else stillSamples=0;
    if(int32_t(Zdt::gripper().flagsMs-t0)>0 && (Zdt::gripper().flags&0x0C)) {
      stalled=true;why="stall flag";break;
    }
  }
  gestureRunningState=false;
  if(Runtime::aborted()) return false;
  if(!stepCount) {notice("GRIP_REFUSED no close frame sent");return false;}
  if(stalled && !moved && !anyAccepted) why="frame not accepted";
  const uint16_t nowMa=holdMa;
  const int32_t travelledPulses=roundDiv(int64_t(travelled)*C::pulsesPerRev,
                                         C::encoderPerRev);
  int32_t followPulses=0;
  const bool followValid=readGripFollowingPulses(followPulses,t0);
  const int32_t netAfter=sentNetState-followPulses;
  noticef("GRIP_NET_CALC cmd=%ld obs=%ld follow=%ld -> %ld",
          long(sentNetState),long(netBefore-travelledPulses),
          long(followPulses),long(netAfter));
  const int32_t cmdPulses=netBefore-sentNetState;
  const bool ranFull=(cmdPulses>0 && travelledPulses*10>=cmdPulses*9);
  const bool noFollow=followValid && abs32(followPulses)<=20;
  const bool atLimit=sentNetState<=minPulsesState+100;
  const bool noPart=moved && hitLimit && ranFull && noFollow && atLimit;
  noticef("GRIP_RESULT steps=%u cmd=%ld obs=%ld follow=%ld peak=%u red=%ld net=%ld verdict=%s",
          unsigned(stepCount),long(cmdPulses),long(travelledPulses),long(followPulses),
          unsigned(peakMa),long(gripMeterFull()),
          long(sentNetState),noPart?"empty":"clamped");
  holdingState=true;
  Zdt::sendGripperCurrent(gripHoldMaNow());
  currentSetState=gripHoldMaNow();
  gripMotionState.running=false;
  readyMsState=millis()+400;
  sentNetState=max(netAfter,minPulsesState);
  if(!gripNetSane()) {
    noticef("GRIP_NET_INSANE after gesture net=%ld; base marked unknown",
            long(sentNetState));
    baseKnownState=zeroValidState=false;
  }
  if(!moved) {
    noticef("GRIP_NO_TRAVEL pos=%ld steps=%u flags=0x%X enabled=%u",
            long(Zdt::gripper().position),unsigned(stepCount),unsigned(Zdt::gripper().flags),
            unsigned(Zdt::gripper().flags&0x01));
  } else if(noPart) {
    noticef("GRIP_NO_PART why=%s net=%ld pulses=%ld limit=%ld..%ld (nothing in the jaws)",
            why,long(sentNetState),long(travelledPulses),
            long(minPulsesState),long(maxPulsesState));
  } else {
    noticef("GRIP_CLAMPED why=%s peak=%umA now=%umA pulses=%ld net=%ld flags=0x%X "
            "hold=%umA%s",why,unsigned(peakMa),unsigned(nowMa),long(travelledPulses),
            long(sentNetState),unsigned(Zdt::gripper().flags),unsigned(gripHoldMaNow()),
            atJawsShut?" near_shut=1 (jaws met: a part pinched near the centre looks the same)":"");
  }
  refreshUi();
  return true;
}

int32_t countsToPulses(int64_t counts) {
  return roundDiv(counts*C::pulsesPerRev,C::encoderPerRev);
}


bool gripStoppedAt(int32_t& position,uint32_t timeout) {
  const uint32_t start=millis();
  do {
    const uint32_t before=Zdt::gripper().speedMs;
    Zdt::queryGripper(0x35);gripWait(25);
    if(Zdt::gripper().speedMs!=before && Zdt::gripper().speedNowRpm==0 && readGripRaw(position))
      return !gripActionAborted();
  } while(millis()-start<timeout && !gripActionAborted());
  return false;
}


bool readGripRaw(int32_t& raw) {
  for(uint8_t attempt=0;attempt<3 && !gripActionAborted();++attempt) {
    const uint32_t before=Zdt::gripper().positionReplies;
    Zdt::queryGripper(0x36);
    const uint32_t start=millis();
    while(millis()-start<80 && !gripActionAborted()) {
      gripWait(1);
      if(Zdt::gripper().positionReplies!=before) {raw=Zdt::gripper().position;return true;}
    }
  }
  return false;
}

bool syncGripNet() {
  int32_t raw=0;
  if(!baseKnownState || !readGripRaw(raw)) return false;
  sentNetState=countsToPulses(int64_t(raw)-baseRawState);
  return gripNetSane();
}

bool gripperAtWorkingBase() {
  return baseKnownState && !gripHomeInProgress() && !holdingState && !gripMotionState.running &&
    !gestureRunningState && Zdt::gripper().positionMs && millis()-Zdt::gripper().positionMs<C::freshMs &&
    abs32(countsToPulses(int64_t(Zdt::gripper().position)-baseRawState))<=C::gripAbsoluteTolerancePulses;
}

bool moveGripToRaw(int32_t target,uint16_t speed,bool allowParallel,bool stageRetract) {
  int32_t raw=0;
  if(!speed || gripMotionState.running || gantryMotion().stopping || (!allowParallel && gantryMotion().running) ||
     !gripStoppedAt(raw)) return false;
  const int32_t initial=countsToPulses(int64_t(target)-raw);
  const int32_t tolerance=C::gripAbsoluteTolerancePulses;
  if(abs32(initial)>C::gripStrokePulses+tolerance) return false;
  const bool up=initial>0;
  if(stageRetract && (target!=baseRawState || initial>tolerance ||
     -initial>inspectionOpeningPulses()+tolerance || holdingState || ServoDriver::pulseUs()>C::servoUpLimitUs))
    return false;
  const uint16_t chunk=up?C::gripOpenChunkPulses:(stageRetract?C::stageRetractChunk:400);
  const uint32_t start=millis();
  int32_t previous=abs32(initial);
  while(previous>tolerance && millis()-start<C::gripHomeTimeoutMs) {
    if(!waitGripperReady()) return false;
    if(gripActionAborted() || (stageRetract && (gantryFault() || gantryMotion().stopping))) return false;
    const uint16_t pulses=uint16_t(min(previous,int32_t(chunk)));
    const GripStepObserved step=gripperStepObserve(up,pulses,speed,false,false);
    const uint32_t travelMs=uint32_t(pulses)*60000UL/(speed*C::pulsesPerRev);
    if(!step.sent || !gripStoppedAt(raw,travelMs+600) || (Zdt::gripper().flags&0x0C)) return false;
    const int32_t remaining=countsToPulses(int64_t(target)-raw);
    if(abs32(remaining)<=tolerance) return true;
    if((remaining>0)!=up || abs32(remaining)>=previous) return false;
    previous=abs32(remaining);
  }
  return previous<=tolerance;
}


void registerGripperDriverHandlers() {
  Zdt::setGripperStallHandler([](uint8_t flags) {
    if(flags&0x0C) zeroValidState=false;
  });
}

bool gripBaseKnown() {return baseKnownState;}
bool gripHolding() {return holdingState;}
int32_t gripperSentNet() {return sentNetState;}
uint32_t gripperReadyMs() {return readyMsState;}
int32_t gripperBaseRaw() {return baseRawState;}
int32_t gripMinPulses() {return minPulsesState;}
int32_t gripMaxPulses() {return maxPulsesState;}
uint16_t gripCurrentOverrideMa() {return currentOverrideState;}
uint16_t gripHoldOverrideMa() {return holdOverrideState;}
uint16_t gripCurrentSetMa() {return currentSetState;}
bool gripGestureRunning() {return gestureRunningState;}
uint8_t gripBootStep() {return bootStepState;}
bool gripperZeroValid() {return zeroValidState;}
bool gripMotionRunning() {return gripMotionState.running;}

void setGripBaseKnown(bool value) {baseKnownState=value;}
void setGripHolding(bool value) {holdingState=value;}
void setGripperSentNet(int32_t value) {sentNetState=value;}
void setGripperReadyMs(uint32_t value) {readyMsState=value;}
void setGripperBaseRaw(int32_t value) {baseRawState=value;}
void setGripMinPulses(int32_t value) {minPulsesState=value;}
void setGripMaxPulses(int32_t value) {maxPulsesState=value;}
void setGripCurrentOverrideMa(uint16_t value) {currentOverrideState=value;}
void setGripHoldOverrideMa(uint16_t value) {holdOverrideState=value;}
void setGripCurrentSetMa(uint16_t value) {currentSetState=value;}
void setGripGestureRunning(bool value) {gestureRunningState=value;}
void setGripperZeroValid(bool value) {zeroValidState=value;}
