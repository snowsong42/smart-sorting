#include "logic/recovery.h"
#include "app/gantry.h"
#include "app/homing.h"
#include "app/real_ui.h"
#include "common/logger.h"
#include "drivers/zdt.h"

namespace {
bool recoveryPendingState=false;
uint32_t recoveryStartedMsState=0;
}

namespace Recovery {
bool request() {
  if(Homing::xyActive() || gantryMotion().running || gantryMotion().stopping || recoveryPendingState)
    return false;
  if(!feedbackReady()) {motionLog().println("ERR feedback unavailable");return false;}
  Zdt::requestClearAxes();
  recoveryStartedMsState=millis();recoveryPendingState=true;
  motionLog().println("RECOVER sent; checking both drivers");
  return true;
}

void cancel() {recoveryPendingState=false;}

bool pending() {return recoveryPendingState;}

uint32_t startedAtMs() {return recoveryStartedMsState;}

Action plan(bool holding,uint8_t recoverStreak) {
  // TODO：持物要求保夹，连续失败应退避复核。两者都不能单独作为可恢复异常停批的理由。
  return (holding || recoverStreak>=kRecoverLimit) ? Action::Abort : Action::Retry;
}

void service() {
  if(!recoveryPendingState) return;
  if(millis()-recoveryStartedMsState>2500) {
    recoveryPendingState=false;motionLog().println("ERR recover timeout; status to inspect");return;
  }
  if(!feedbackReady()) return;
  for(const Axis& a:Zdt::axes())
    if(!a.clearAck || a.statusMs<=recoveryStartedMsState || a.stall ||
       !a.enabled || a.speedNowRpm!=0) return;
  recoveryPendingState=false;
  gantryClearFault();
  updateStatus();refreshUi();motionLog().println("RECOVERED; axes stationary");
}
}
