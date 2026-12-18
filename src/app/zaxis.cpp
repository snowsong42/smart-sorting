#include "config.h"
#include "app/gantry.h"
#include "app/gripper.h"
#include "app/pick.h"
#include "app/real_ui.h"
#include "app/zaxis.h"
#include "common/logger.h"
#include "drivers/servo.h"

namespace {
bool zHalted=false;
bool zLastBottom=false;
bool zInterrupted() {return zHalted || Runtime::aborted();}
}

void stopZMotion() {zHalted=true;}

bool raiseServo() {
  zHalted=false;
  const uint32_t start=millis();
  int16_t us=ServoDriver::pulseUs();
  do {
    if(zInterrupted()) return false;
    if(millis()-start>=C::zLiftTimeoutMs) {
      noticef("Z_LIFT timeout us=%d",int(ServoDriver::pulseUs()));
      return false;
    }
    us=max<int16_t>(C::servoStartUs,us-C::servoRaiseStepUs);
    const int16_t read=ServoDriver::writeAndRead(us);
    if(read!=us) {
      noticef("Z_LIFT pwm_mismatch requested=%d read=%d",int(us),int(read));
      return false;
    }
    serviceWhileWaiting(C::servoRaiseDwellMs);
  } while(us!=C::servoStartUs);
  refreshUi();
  return !zInterrupted() && ServoDriver::pulseUs()==C::servoStartUs;
}

bool lowerForInspectionDrop() {
  zHalted=false;
  if(zInterrupted() || !stationary() || !gripHolding() ||
     ServoDriver::pulseUs()>C::servoUpLimitUs || ServoDriver::contactPin()>=0) return false;
  int16_t us=ServoDriver::pulseUs();
  while(us<C::stageReleaseUs) {
    us=min<int16_t>(us+C::zProbeStepUs,C::stageReleaseUs);
    ServoDriver::writeUs(us);
    serviceWhileWaiting(C::zProbeDwellMs);
    if(zInterrupted() || !stationary()) return false;
    if(ServoDriver::contactPin()>=0) {
      serviceWhileWaiting(15);
      if(zInterrupted() || !stationary()) return false;
      if(ServoDriver::contactPin()>=0) break;
    }
  }
  noticef("STAGE LOWER us=%d contact=%u",int(us),unsigned(ServoDriver::contactMask()));
  return true;
}

bool lowerForBox5Push() {
  zHalted=false;
  const int16_t start=ServoDriver::pulseUs();
  if(zInterrupted() || !stationary() || !gripBaseKnown() || gripHolding() ||
     gripMotionRunning() || gripGestureRunning() ||
     start>C::servoUpLimitUs || start>=C::box5PushUs ||
     ServoDriver::contactPin()>=0) {
    noticef("BOX5 PUSH_Z_REFUSED us=%d",int(start));
    return false;
  }
  int16_t us=start;
  noticef("BOX5 PUSH_Z_DESCEND from=%d to=%d",int(start),int(C::box5PushUs));
  while(us<C::box5PushUs) {
    if(zInterrupted() || !stationary()) return false;
    us=min<int16_t>(int16_t(us+C::zProbeStepUs),C::box5PushUs);
    ServoDriver::writeUs(us);
    serviceWhileWaiting(C::zProbeDwellMs);
    if(zInterrupted() || !stationary()) return false;
    if(ServoDriver::contactPin()>=0) {
      serviceWhileWaiting(15);
      if(zInterrupted() || !stationary()) return false;
      if(ServoDriver::contactPin()>=0) {
        noticef("BOX5 PUSH_Z_CONTACT %s us=%d",
                ServoDriver::contactName(uint8_t(ServoDriver::contactPin())),
                int(ServoDriver::pulseUs()));
        return false;
      }
    }
  }
  noticef("BOX5 PUSH_Z us=%d",int(ServoDriver::pulseUs()));
  return !zInterrupted() && ServoDriver::pulseUs()==C::box5PushUs;
}

bool zDescendToContact(int16_t preOpenUs,bool (*preOpen)(),int16_t maxUs) {
  zHalted=false;
  zLastBottom=false;
  if(!stationary() || gantryFault()) {
    notice("Z_REFUSED XY busy or fault");
    return false;
  }
  if(ServoDriver::contactPin()>=0) {
    noticef("Z_TOUCH_STUCK %s before descent; raising to free it",
            ServoDriver::contactName(uint8_t(ServoDriver::contactPin())));
    raiseServo();
    serviceWhileWaiting(C::servoRaiseMs);
    if(ServoDriver::contactPin()>=0) {
      noticef("Z_TOUCH_STILL %s us=%d; clamp in place (no descent)",
              ServoDriver::contactName(uint8_t(ServoDriver::contactPin())),int(ServoDriver::pulseUs()));
      zLastBottom=false;
      return true;
    }
  }
  const int16_t startUs=ServoDriver::pulseUs();
  noticef("Z_DESCEND from=%dus step=%d dwell=%ums",startUs,C::zProbeStepUs,
          unsigned(C::zProbeDwellMs));
  int16_t us=startUs;
  uint16_t steps=0;
  int8_t hit=-1;
  while(true) {
    if(zInterrupted()) return false;
    if(preOpen && us>=preOpenUs) {
      noticef("Z_PREOPEN_HOLD us=%d",us);
      serviceWhileWaiting(C::zPreOpenHoldMs);
      if(zInterrupted()) return false;
      const bool opened=preOpen();
      preOpen=nullptr;
      serviceWhileWaiting(C::zPreOpenSettleMs);
      noticef("Z_PREOPEN_DONE us=%d ok=%u net=%ld",us,opened?1U:0U,
              long(gripperSentNet()));
      if(zInterrupted() || (!opened && Runtime::active())) return false;
    }
    if(us>=maxUs) break;
    const int16_t limit=preOpen?min(preOpenUs,maxUs):maxUs;
    us=min<int16_t>(us+C::zProbeStepUs,limit);
    ServoDriver::writeUs(us);
    ++steps;
    serviceWhileWaiting(C::zProbeDwellMs);
    if(zInterrupted()) return false;
    const int8_t seen=ServoDriver::contactPin();
    if(seen>=0) {
      serviceWhileWaiting(15);
      if(zInterrupted()) return false;
      if(ServoDriver::contactPin()==seen) {hit=seen;break;}
    }
  }
  if(hit>=0) {
    const int16_t rest=int16_t(ServoDriver::pulseUs()-C::zProbeBackoffUs);
    ServoDriver::writeAndRead(rest);
    noticef("Z_CONTACT %s us=%d steps=%u hold=%d",ServoDriver::contactName(uint8_t(hit)),us,
            unsigned(steps),int(ServoDriver::pulseUs()));
    refreshUi();
    return true;
  }
  zLastBottom=true;
  noticef("Z_BOTTOM us=%d steps=%u no contact; clamping anyway",us,unsigned(steps));
  refreshUi();
  return true;
}
