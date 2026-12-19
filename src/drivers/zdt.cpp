#include "drivers/zdt.h"
#include "common/board.h"
#include "common/logger.h"
#include "common/math_utils.h"
#include "common/crc8.h"
#include <string.h>

namespace {
Uart motor1Serial(Board::motor1Rx,Board::motor1Tx);
Uart motor2Serial(Board::motor2Rx,Board::motor2Tx);
Uart gripperSerial(Board::gripperRx,Board::gripperTx);
Axis axisStore[2]={{&motor1Serial,0},{&motor2Serial,1}};
GripperFeedback gripFeedback;
int32_t gripperJumpCandidate=0;
bool gripperJumpPending=false;
bool positionRetryDue[2]={};
bool positionRetrySent[2]={};
uint32_t nextQueryMs=200,nextGripperQueryMs=0;
uint8_t queryIndex=0,gripperQueryIndex=0;

void (*referenceLostHandler)(uint8_t)=nullptr;
void (*stallHandler)(uint8_t)=nullptr;
void (*moveRejectedHandler)(uint8_t)=nullptr;
void (*stopRejectedHandler)(uint8_t)=nullptr;
void (*gripperStallHandler)(uint8_t)=nullptr;
bool (*retryGate)()=nullptr;

constexpr uint8_t kGripperContactRpm=5;

int32_t axisPulses(const Axis& a) {
  return roundDiv((a.raw-a.origin)*C::pulsesPerRev,C::encoderPerRev);
}
}

namespace Zdt {
Axis (&axes())[2] {return axisStore;}
Axis& axis(uint8_t index) {return axisStore[index];}
GripperFeedback& gripper() {return gripFeedback;}

void begin() {
  motor1Serial.begin(C::baud);
  motor2Serial.begin(C::baud);
  gripperSerial.begin(C::baud);
}

void sendGripperMoveFrame(bool reverse,uint32_t count,uint16_t speed,uint8_t mode) {
  uint8_t frame[13]={C::address,0xFD,uint8_t(reverse),
    uint8_t(speed>>8),uint8_t(speed),C::gripperAcceleration,
    uint8_t(count>>24),uint8_t(count>>16),uint8_t(count>>8),uint8_t(count),
    mode,0x00,0};
  frame[12]=Crc8::compute(frame,12);
  gripperSerial.write(frame,sizeof(frame));
  gripperSerial.flush();
}

bool decodeGripperSigned(int32_t& output) {
  if(gripFeedback.frame[2]>1) return false;
  const uint32_t magnitude=(uint32_t(gripFeedback.frame[3])<<24) |
    (uint32_t(gripFeedback.frame[4])<<16) |
    (uint32_t(gripFeedback.frame[5])<<8) | gripFeedback.frame[6];
  if(magnitude>INT32_MAX) return false;
  output=gripFeedback.frame[2]?-int32_t(magnitude):int32_t(magnitude);
  return true;
}

void serviceGripperRx() {
  GripperFeedback &g=gripFeedback;
  while(gripperSerial.available()) {
    const uint8_t b=uint8_t(gripperSerial.read());
    ++g.rxBytes;
    if(g.used && millis()-g.lastByteMs>50) g.used=0;
    g.lastByteMs=millis();
    if(g.used==0) {if(b==C::address) g.frame[g.used++]=b;}
    else if(g.used==1) {
      if(b==0xFD || b==0xFE || b==0x3A || b==0x27 || b==0x35 ||
         b==0x36 || b==0x37 || b==0x32 || b==0x0E || b==0xF3 ||
         b==0x45 || b==0x4C || b==0x5C || b==0x9A || b==0x9C || b==0x3B) {
        g.frame[g.used++]=b;
        g.expected=(b==0x36 || b==0x37 || b==0x32)?8:(b==0x35?6:(b==0x27?5:4));
      } else if(b==0x02 || b==0x9F || b==0xE2 || b==0xEE) {
        g.frame[g.used++]=b;g.expected=3;
      } else g.used=b==C::address?1:0;
    } else {
      g.frame[g.used++]=b;
      if(g.used==g.expected) {
        if(b==Crc8::compute(g.frame,uint8_t(g.expected-1))) {
          const uint8_t code=g.frame[1];
          if(code==0xFD || code==0xFE || code==0x0E || code==0xF3 ||
             code==0x45 || code==0x4C || code==0x5C || code==0x9A || code==0x9C ||
             code==0x02 || code==0x9F || code==0xE2 || code==0xEE) {
            g.lastResult=(code==0x02 || code==0x9F || code==0xE2 ||
                          code==0xEE)?code:g.frame[2];
            g.lastCommand=code;g.lastMs=millis();++g.ackCount;
          } else if(code==0x3B) {
            g.homeFlags=g.frame[2];g.homeFlagsMs=millis();
          } else if(code==0x3A) {
            g.flags=g.frame[2];g.flagsMs=millis();
            if(g.flags&0x0C && gripperStallHandler) gripperStallHandler(g.flags);
          } else if(code==0x27) {
            const uint16_t ma=(uint16_t(g.frame[2])<<8)|g.frame[3];
            if(ma<=5000) {
              g.phaseCurrentMa=ma;
              g.currentMs=millis();
            } else {
              ++g.badFrames;
              noticef("GRIP_CURRENT suspect raw=%umA ignored",unsigned(ma));
            }
          } else if(code==0x35 && g.frame[2]<=1) {
            g.speedNowRpm=int16_t((uint16_t(g.frame[3])<<8)|g.frame[4]);
            if(g.frame[2]) g.speedNowRpm=-g.speedNowRpm;
            g.speedMs=millis();
          } else if(code==0x36) {
            int32_t value=0;
            if(decodeGripperSigned(value)) {
              const bool farOut=abs32(value)>C::gripMaxPosCounts;
              const bool bigJump=abs32(value-g.position)>C::gripMaxJumpCounts;
              if(farOut) {
                if(g.positionRejects<60000) ++g.positionRejects;
              } else if(bigJump && !(gripperJumpPending &&
                                     abs32(value-gripperJumpCandidate)<=C::gripMaxJumpCounts)) {
                gripperJumpPending=true;gripperJumpCandidate=value;
                if(g.positionRejects<60000) ++g.positionRejects;
              } else {
                gripperJumpPending=false;
                g.position=value;
                g.positionMs=millis();
                ++g.positionReplies;
              }
            }
          } else if(code==0x32 && decodeGripperSigned(g.pulseCount)) {
            g.pulseMs=millis();
          } else if(code==0x37) {
            int32_t error=0;
            const int32_t limit=C::gripMaxPosCounts;
            if(decodeGripperSigned(error) && error>=-limit && error<=limit) {
              g.positionError=error;
              g.errorMs=millis();
            } else ++g.badFrames;
          } else ++g.badFrames;
        } else ++g.badFrames;
        g.used=0;
      }
    }
  }
}

void sendGripperCurrent(uint16_t milliamps) {
  uint8_t frame[7]={C::address,0x45,0x66,0x00,
                    uint8_t(milliamps>>8),uint8_t(milliamps),0};
  frame[6]=Crc8::compute(frame,6);
  gripperSerial.write(frame,sizeof(frame));
  gripperSerial.flush();
}

void serviceGripperQueries(bool moving) {
  if(int32_t(millis()-nextGripperQueryMs)<0) return;
  const uint8_t code[3]={0x36,0x3A,0x35};
  const uint8_t query=code[(gripperQueryIndex++)%3];
  queryGripper(query);
  nextGripperQueryMs=millis()+(moving?100:450);
}

void queryGripper(uint8_t code) {
  uint8_t frame[3]={C::address,code,0};
  frame[2]=Crc8::compute(frame,2);
  gripperSerial.write(frame,sizeof(frame));
}

void stopGripper(bool flush) {
  uint8_t frame[5]={C::address,0xFE,0x98,0x00,0};
  frame[4]=Crc8::compute(frame,4);
  gripperSerial.write(frame,sizeof(frame));
  if(flush) gripperSerial.flush();
}

void interruptGripper(bool flush) {
  uint8_t frame[4]={C::address,0x9C,0x48,0};
  frame[3]=Crc8::compute(frame,3);
  gripperSerial.write(frame,sizeof(frame));
  if(flush) gripperSerial.flush();
}

void clearGripperFault(bool flush) {
  uint8_t frame[4]={C::address,0x0E,0x52,0};
  frame[3]=Crc8::compute(frame,3);
  gripperSerial.write(frame,sizeof(frame));
  if(flush) gripperSerial.flush();
}

void enableGripper(bool flush) {
  uint8_t frame[6]={C::address,0xF3,0xAB,0x01,0x00,0};
  frame[5]=Crc8::compute(frame,5);
  gripperSerial.write(frame,sizeof(frame));
  if(flush) gripperSerial.flush();
}

void sendGripperRearAngle(uint16_t tenthsDeg) {
  uint8_t frame[7]={C::address,0x5C,0xAC,0x00,
                    uint8_t(tenthsDeg>>8),uint8_t(tenthsDeg),0};
  frame[6]=Crc8::compute(frame,6);
  gripperSerial.write(frame,sizeof(frame));
  gripperSerial.flush();
}

void sendGripperHomeConfig(uint16_t detectMa,uint32_t timeoutMs) {
  uint8_t frame[]={C::address,0x4C,0xAE,0x00,0x02,
    uint8_t(!C::gripperUpReverse),0,uint8_t(C::gripHomeRpm),
    uint8_t(timeoutMs>>24),uint8_t(timeoutMs>>16),uint8_t(timeoutMs>>8),uint8_t(timeoutMs),
    0,uint8_t(kGripperContactRpm),uint8_t(detectMa>>8),uint8_t(detectMa),0,180,0,0};
  frame[sizeof(frame)-1]=Crc8::compute(frame,uint8_t(sizeof(frame)-1));
  gripperSerial.write(frame,sizeof(frame));
  gripperSerial.flush();
}

uint8_t gripSettingCommand(GripSetting setting) {
  switch(setting) {
    case GripSetting::Current: return 0x45;
    case GripSetting::ClearFault: return 0x0E;
    case GripSetting::Enable: return 0xF3;
    case GripSetting::RearAngle: return 0x5C;
    case GripSetting::HomeStart: return 0x9A;
  }
  return 0;
}

uint8_t sendGripperSetting(GripSetting setting,uint16_t arg,uint32_t timeoutMs,
                           YieldFn yield,CancelFn cancel) {
  uint8_t frame[8]={};
  uint8_t n=0;
  frame[n++]=C::address;
  switch(setting) {
    case GripSetting::Current:
      frame[n++]=0x45;frame[n++]=0x66;frame[n++]=0x00;
      frame[n++]=uint8_t(arg>>8);frame[n++]=uint8_t(arg);
      break;
    case GripSetting::ClearFault:
      frame[n++]=0x0E;frame[n++]=0x52;
      break;
    case GripSetting::Enable:
      frame[n++]=0xF3;frame[n++]=0xAB;frame[n++]=0x01;frame[n++]=0x00;
      break;
    case GripSetting::RearAngle:
      frame[n++]=0x5C;frame[n++]=0xAC;frame[n++]=0x00;
      frame[n++]=uint8_t(arg>>8);frame[n++]=uint8_t(arg);
      break;
    case GripSetting::HomeStart:
      frame[n++]=0x9A;frame[n++]=0x02;frame[n++]=0x00;
      break;
  }
  frame[n]=Crc8::compute(frame,n);
  ++n;
  const uint32_t before=gripFeedback.ackCount;
  gripperSerial.write(frame,n);
  gripperSerial.flush();
  const uint32_t start=millis();
  while(millis()-start<timeoutMs) {
    if(cancel && cancel()) return 0xFF;
    if(yield) yield(1); else delay(1);
    if(gripFeedback.ackCount!=before && gripFeedback.lastCommand==frame[1])
      return gripFeedback.lastResult;
  }
  return 0xFF;
}

uint8_t sendGripperHomingConfigSetting(uint16_t detectMa,uint32_t homingTimeoutMs,
                                       uint32_t replyTimeoutMs,YieldFn yield,CancelFn cancel) {
  uint8_t frame[]={C::address,0x4C,0xAE,0x00,0x02,
    uint8_t(!C::gripperUpReverse),0,uint8_t(C::gripHomeRpm),
    uint8_t(homingTimeoutMs>>24),uint8_t(homingTimeoutMs>>16),
    uint8_t(homingTimeoutMs>>8),uint8_t(homingTimeoutMs),
    0,uint8_t(kGripperContactRpm),uint8_t(detectMa>>8),uint8_t(detectMa),0,180,0,0};
  frame[sizeof(frame)-1]=Crc8::compute(frame,uint8_t(sizeof(frame)-1));
  const uint32_t before=gripFeedback.ackCount;
  gripperSerial.write(frame,sizeof(frame));
  gripperSerial.flush();
  const uint32_t start=millis();
  while(millis()-start<replyTimeoutMs) {
    if(cancel && cancel()) return 0xFF;
    if(yield) yield(1); else delay(1);
    if(gripFeedback.ackCount!=before && gripFeedback.lastCommand==frame[1])
      return gripFeedback.lastResult;
  }
  return 0xFF;
}

// M1/M2 位置帧。两电机发送前一并置位 accepted/reached，便于运动状态机判据。
bool sendPosition(Axis& a,int32_t delta,uint16_t speed) {
  const uint32_t count=uint32_t(abs32(delta));
  const bool reverse=(delta<0)!=C::reversePositive[a.index];
  uint8_t frame[13]={
    C::address,0xFD,uint8_t(reverse),uint8_t(speed>>8),uint8_t(speed),
    C::acceleration,uint8_t(count>>24),uint8_t(count>>16),
    uint8_t(count>>8),uint8_t(count),0x02,0x00,0};
  frame[12]=Crc8::compute(frame,12);
  a.accepted=false;a.reached=false;a.targetPulse=axisPulses(a)+delta;
  const size_t sent=a.port->write(frame,sizeof(frame));
  a.port->flush();
  if(sent==sizeof(frame)) {
    a.pending=0xFD;
    a.pendingMs=millis();
  }
  return sent==sizeof(frame);
}

void consumeAxisFrame(Axis& a) {
  const uint8_t code=a.frame[1];
  if(a.frame[a.expected-1]!=Crc8::compute(a.frame,uint8_t(a.expected-1))) {++a.badChecksum;return;}
  if(code==0x36 && a.frame[2]<=1) {
    uint32_t magnitude=0;
    for(uint8_t i=3;i<7;++i) magnitude=(magnitude<<8)|a.frame[i];
    const int64_t fresh=a.frame[2]?-int64_t(magnitude):int64_t(magnitude);
    if(a.pending==code) a.pending=0;
    const uint32_t now=millis();
    const bool confirming=a.positionCandidatePending && now-a.positionCandidateMs<C::freshMs;
    const uint32_t measuredAt=confirming?a.positionCandidateMs:now;
    const uint32_t elapsed=min<uint32_t>(measuredAt-a.positionMs,C::freshMs);
    const uint16_t rpm=max(C::speedRpm,C::homingSpeedRpm);
    const int64_t maxJump=C::encoderPerRev+int64_t(C::encoderPerRev)*rpm*elapsed/30000;
    const int64_t jump=fresh-a.raw;
    constexpr uint32_t maxRaw=1000UL*C::encoderPerRev;
    const bool impossible=magnitude>maxRaw;
    if(impossible || (a.baseline && (jump>maxJump || jump<-maxJump))) {
      ++a.positionRejects;
      if(retryGate && retryGate() && !positionRetrySent[a.index])
        positionRetryDue[a.index]=true;
      if((a.positionRejects&(a.positionRejects-1))==0)
        noticef("POS_FRAME_REJECT M%u raw=%ld",unsigned(a.index+1),long(fresh));
      const int64_t fromCandidate=fresh-a.positionCandidate;
      const int64_t candidateRange=C::encoderPerRev+
        int64_t(C::encoderPerRev)*rpm*(now-a.positionCandidateMs)/30000;
      const bool repeated=!impossible && confirming &&
                           fromCandidate>=-candidateRange && fromCandidate<=candidateRange;
      a.positionCandidate=fresh;
      a.positionCandidateMs=now;
      a.positionCandidatePending=!impossible;
      if(!repeated) return;
      if(referenceLostHandler) referenceLostHandler(a.index);
      a.origin=fresh;
    }
    a.positionCandidatePending=false;
    a.raw=fresh;
    if(!a.baseline) {a.origin=a.raw;a.baseline=true;}
    a.positionMs=now;a.timeouts=0;
    positionRetryDue[a.index]=false;
    ++a.positionReplies;
  } else if(code==0x3A) {
    ++a.statusReplies;
    a.lastFlags=a.frame[2];
    a.enabled=(a.frame[2]&0x01)!=0;
    a.reached=(a.frame[2]&0x02)!=0;
    a.stall=(a.frame[2]&0x0C)!=0;
    a.statusMs=millis();a.timeouts=0;
    if(a.pending==code) a.pending=0;
    if(a.stall && stallHandler) stallHandler(a.index);
  } else if(code==0x35 && a.frame[2]<=1) {
    const int16_t rpm=int16_t((uint16_t(a.frame[3])<<8)|a.frame[4]);
    if(rpm>1000 || rpm<-1000) {
      ++a.badChecksum;
      if(a.pending==code) a.pending=0;
      return;
    }
    a.speedNowRpm=a.frame[2]?-rpm:rpm;
    a.speedMs=millis();a.timeouts=0;
    if(a.pending==code) a.pending=0;
  } else if(code==0x3B) {
    a.homeFlags=a.frame[2];a.homeFlagsMs=millis();
  } else if(code==0x3C) {
    a.homeFlags=a.frame[2];a.homeMotionFlags=a.frame[3];
    a.homeFlagsMs=millis();a.statusMs=millis();
    a.lastFlags=a.frame[3];
    a.enabled=(a.frame[3]&0x01)!=0;
    a.reached=(a.frame[3]&0x02)!=0;
    a.stall=(a.frame[3]&0x0C)!=0;
    if(a.pending==code) a.pending=0;
  } else if(code==0x27) {
    a.seekCurrentMa=(uint16_t(a.frame[2])<<8)|a.frame[3];
    a.seekCurrentValid=true;
    if(a.pending==code) a.pending=0;
  } else if(code==0x45) {
    a.currentLimitAck=a.frame[2];
  } else if(code==0x3F) {
    a.rearAngleRaw[0]=a.frame[2];a.rearAngleRaw[1]=a.frame[3];
    a.rearAngleValid=true;
  } else if(code==0x22) {
    memcpy(a.homingParam,a.frame,sizeof(a.homingParam));
    a.homingParamValid=true;
  } else if(code==0x5C) {
    a.rearAck=a.frame[2];
  } else if(code==0x4C) {
    a.homeConfigAck=a.frame[2];
  } else if(code==0x9A) {
    a.homeStartAck=a.frame[2];
  } else if(code==0xFD) {
    ++a.commandReplies;
    a.lastCmdResult=a.frame[2];
    if(a.pending==0xFD) a.pending=0;
    if(a.frame[2]==0x02 || a.frame[2]==0x9F) a.accepted=true;
    else if(moveRejectedHandler) moveRejectedHandler(a.index);
  } else if(code==0xFE && a.frame[2]!=0x02 && a.frame[2]!=0x9F) {
    if(stopRejectedHandler) stopRejectedHandler(a.index);
  } else if(code==0x0E) {
    a.clearResult=a.frame[2];
    a.clearAck=a.clearResult==0x02;
  }
}

void acceptAxisByte(Axis& a,uint8_t value) {
  ++a.rxBytes;
  if(a.used && millis()-a.lastByteMs>40) a.used=0;
  a.lastByteMs=millis();
  if(a.used==0) {if(value==C::address) a.frame[a.used++]=value;return;}
  if(a.used==1) {
    if(value!=0x36 && value!=0x3A && value!=0x35 && value!=0xFD &&
       value!=0xFE && value!=0x0E && value!=0x3B && value!=0x3C &&
       value!=0x4C && value!=0x9A && value!=0x9C && value!=0x27 &&
       value!=0x3F && value!=0x22 && value!=0x5C && value!=0xFF &&
       value!=0x45) {
      a.used=value==C::address?1:0;return;
    }
    a.frame[a.used++]=value;
    a.expected=value==0x36?8:(value==0x35?6:(value==0x3C?5:
               (value==0x27?5:(value==0x3F?5:(value==0x22?18:4)))));
    return;
  }
  a.frame[a.used++]=value;
  if(a.used==a.expected) {consumeAxisFrame(a);a.used=0;}
}

void serviceAxis(Axis& a) {
  while(a.port->available()) acceptAxisByte(a,uint8_t(a.port->read()));
  if(a.pending && millis()-a.pendingMs>C::replyTimeoutMs) {
    if(a.pending!=0xFD&&a.timeouts<255) ++a.timeouts;
    a.pending=0;
  }
}

void queryAxis(Axis& a,uint8_t code) {
  if(a.pending) return;
  uint8_t frame[3]={C::address,code,0};
  frame[2]=Crc8::compute(frame,2);
  a.pending=code;a.pendingMs=millis();a.txBytes+=a.port->write(frame,sizeof(frame));
  ++a.queriesSent;
}

void sendQuery(uint8_t motor,uint8_t code) {
  uint8_t frame[3]={C::address,code,0};
  frame[2]=Crc8::compute(frame,2);
  axisStore[motor].port->write(frame,sizeof(frame));
  axisStore[motor].port->flush();
}

void serviceQueries() {
  if(int32_t(millis()-nextQueryMs)<0) return;
  const uint8_t code[3]={0x36,0x3A,0x35};
  const uint8_t i=queryIndex%2;
  const uint8_t request=code[(queryIndex/2)%3];
  if(request==0x36 && !axisStore[i].pending) {
    positionRetrySent[i]=false;
    positionRetryDue[i]=false;
  }
  queryAxis(axisStore[i],request);
  const uint8_t peer=1-i;
  if(positionRetryDue[peer]) {
    positionRetryDue[peer]=false;
    Axis& a=axisStore[peer];
    if(retryGate && retryGate() && !a.pending && millis()-a.lastByteMs>=12) {
      positionRetrySent[peer]=true;
      queryAxis(a,0x36);
    }
  }
  queryIndex=(queryIndex+1)%6;
  nextQueryMs=millis()+60;
}

void resetQueryTimer(uint32_t whenMs) {nextQueryMs=whenMs;}

void stopAxes(bool flush) {
  uint8_t frame[5]={C::address,0xFE,0x98,0x00,0};
  frame[4]=Crc8::compute(frame,4);
  for(Axis& a:axisStore) {
    a.port->write(frame,sizeof(frame));
    if(flush) a.port->flush();
    a.reached=false;
  }
}

void interruptAxes(bool flush) {
  uint8_t frame[4]={C::address,0x9C,0x48,0};
  frame[3]=Crc8::compute(frame,3);
  for(Axis& a:axisStore) {
    a.port->write(frame,sizeof(frame));
    if(flush) a.port->flush();
  }
}

void requestClearAxes() {
  uint8_t frame[4]={C::address,0x0E,0x52,0};
  frame[3]=Crc8::compute(frame,3);
  for(Axis& a:axisStore) {a.clearAck=false;a.clearResult=0xFF;a.port->write(frame,sizeof(frame));}
}

void sendClosedLoopCurrent(uint16_t milliamps) {
  uint8_t frame[7]={C::address,0x45,0x66,0x00,
                    uint8_t(milliamps>>8),uint8_t(milliamps),0};
  frame[6]=Crc8::compute(frame,6);
  for(Axis& a:axisStore) {
    a.currentLimitAck=0xFF;
    a.port->write(frame,sizeof(frame));
    a.port->flush();
  }
}

void resetCurrentAck() {
  for(Axis& a:axisStore) a.currentLimitAck=0xFF;
}

void sendClosedLoopCurrentTo(uint8_t motor,uint16_t milliamps) {
  uint8_t frame[7]={C::address,0x45,0x66,0x00,
                    uint8_t(milliamps>>8),uint8_t(milliamps),0};
  frame[6]=Crc8::compute(frame,6);
  axisStore[motor].port->write(frame,sizeof(frame));
  axisStore[motor].port->flush();
}

void sendRearAngle(uint16_t tenthsDeg) {
  uint8_t frame[7]={C::address,0x5C,0xAC,0x00,
                    uint8_t(tenthsDeg>>8),uint8_t(tenthsDeg),0};
  frame[6]=Crc8::compute(frame,6);
  for(Axis& a:axisStore) {
    a.rearAck=0xFF;
    a.port->write(frame,sizeof(frame));
    a.port->flush();
  }
}

void sendHomeStart(uint8_t motor,bool syncStart) {
  uint8_t frame[5]={C::address,0x9A,0x02,uint8_t(syncStart?0x01:0x00),0};
  frame[4]=Crc8::compute(frame,4);
  axisStore[motor].port->write(frame,sizeof(frame));
  axisStore[motor].port->flush();
}

void sendSyncHoming() {
  uint8_t frame[4]={0x00,0xFF,0x66,0};
  frame[3]=Crc8::compute(frame,3);
  for(Axis& a:axisStore) {a.port->write(frame,sizeof(frame));a.port->flush();}
}

void queryCurrentAxes() {
  uint8_t frame[3]={C::address,0x27,0};
  frame[2]=Crc8::compute(frame,2);
  for(Axis& a:axisStore) {a.port->write(frame,sizeof(frame));a.port->flush();}
}

void sendHomeConfig(uint8_t motor,uint8_t direction,uint16_t speedRpm,
                    uint16_t detectRpm,uint16_t detectMa,uint16_t detectMs,
                    uint32_t timeoutMs) {
  uint8_t frame[20]={C::address,0x4C,0xAE,0x00,0x02,direction,
    uint8_t(speedRpm>>8),uint8_t(speedRpm),
    uint8_t(timeoutMs>>24),uint8_t(timeoutMs>>16),uint8_t(timeoutMs>>8),uint8_t(timeoutMs),
    uint8_t(detectRpm>>8),uint8_t(detectRpm),
    uint8_t(detectMa>>8),uint8_t(detectMa),
    uint8_t(detectMs>>8),uint8_t(detectMs),
    0x00,0};
  frame[19]=Crc8::compute(frame,19);
  axisStore[motor].homeConfigAck=0xFF;
  axisStore[motor].port->write(frame,sizeof(frame));
  axisStore[motor].port->flush();
}

void clearLatchedStall(const char* why) {
  if(!axisStore[0].stall && !axisStore[1].stall) return;
  uint8_t frame[4]={C::address,0x0E,0x52,0};
  frame[3]=Crc8::compute(frame,3);
  for(Axis& a:axisStore) {
    a.stall=false;
    a.port->write(frame,sizeof(frame));
    a.port->flush();
  }
  noticef("HOME_STALL_CLEARED %s",why);
}

// 把驱动器通讯校验方式设为 CRC-8 并写入其 Flash（0x42/0x6C 读配置 -> 0x48/0xD1 写配置）。
// 只在启动时做一次；驱动器已经是 CRC8 时只读不写。首次从出厂 0x6B 切换时，读/写配置帧
// 仍要用驱动器当前校验方式（0x6B），所以这里有仅用于配置的 0x6B 兼容分支。
namespace {
constexpr uint8_t kLegacyChecksum=0x6B;

void drainDriverPort(Uart* port) {
  while(port->available()) (void)port->read();
}

bool readDriverConfig(Uart* port,bool legacyChecksum,uint8_t params[28],uint32_t timeoutMs) {
  drainDriverPort(port);
  uint8_t request[4]={C::address,0x42,0x6C,0};
  request[3]=legacyChecksum?kLegacyChecksum:Crc8::compute(request,3);
  port->write(request,sizeof(request));
  port->flush();
  uint8_t buffer[48]; uint8_t used=0;
  const uint32_t start=millis();
  while(millis()-start<timeoutMs) {
    while(port->available() && used<sizeof(buffer)) buffer[used++]=uint8_t(port->read());
    for(uint8_t i=0;i+33<=used;++i) {
      if(buffer[i]!=C::address || buffer[i+1]!=0x42 || buffer[i+2]!=0x21 || buffer[i+3]!=0x15) continue;
      const uint8_t* frame=buffer+i;
      if(frame[32]!=(legacyChecksum?kLegacyChecksum:Crc8::compute(frame,32))) return false;
      memcpy(params,frame+4,28);
      return true;
    }
    delay(1);
  }
  return false;
}

bool writeDriverConfig(Uart* port,bool legacyChecksum,const uint8_t params[28]) {
  uint8_t frame[33];
  frame[0]=C::address; frame[1]=0x48; frame[2]=0xD1;
  frame[3]=0x01;                      // 存储到驱动器 Flash，之后上电保持 CRC8
  memcpy(frame+4,params,28);
  frame[32]=legacyChecksum?kLegacyChecksum:Crc8::compute(frame,32);
  drainDriverPort(port);
  port->write(frame,sizeof(frame));
  port->flush();
  uint8_t buffer[16]; uint8_t used=0;
  const uint32_t start=millis();
  while(millis()-start<300) {
    while(port->available() && used<sizeof(buffer)) buffer[used++]=uint8_t(port->read());
    for(uint8_t i=0;i+4<=used;++i) {
      if(buffer[i]!=C::address || buffer[i+1]!=0x48) continue;
      const uint8_t* reply=buffer+i;
      const uint8_t oldCheck=legacyChecksum?kLegacyChecksum:Crc8::compute(reply,3);
      const uint8_t newCheck=legacyChecksum?Crc8::compute(reply,3):kLegacyChecksum;
      if(reply[3]==oldCheck || reply[3]==newCheck) return reply[2]==0x02;
    }
    delay(1);
  }
  return false;
}

bool provisionCrc8(Uart* port,const char* name) {
  uint8_t params[28];
  bool legacy=false;
  bool found=readDriverConfig(port,false,params,200);
  if(!found) {
    legacy=true;
    found=readDriverConfig(port,true,params,200);
  }
  if(!found) {
    noticef("CRC8 %s config read failed",name);
    return false;
  }
  if(params[17]==0x02) return true;  // 已经是 CRC8
  params[7]=0;    // 读回第12字节(自动熄屏)；写入帧同位为保留
  params[16]=0;   // 读回第21字节(ID/地址)；写入帧同位为保留
  params[17]=0x02; // 第22字节：通讯校验方式=CRC8
  writeDriverConfig(port,legacy,params);
  delay(30);
  uint8_t verify[28];
  if(!readDriverConfig(port,false,verify,250) || verify[17]!=0x02) {
    noticef("CRC8 %s verify failed",name);
    return false;
  }
  noticef("CRC8 %s set",name);
  return true;
}
}

bool ensureCrc8() {
  for(uint8_t attempt=0;attempt<4;++attempt) {
    const bool ok=provisionCrc8(&motor1Serial,"M1") &&
                  provisionCrc8(&motor2Serial,"M2") &&
                  provisionCrc8(&gripperSerial,"GRIP");
    if(ok) {
      drainDriverPort(&motor1Serial);
      drainDriverPort(&motor2Serial);
      drainDriverPort(&gripperSerial);
      axisStore[0].used=axisStore[1].used=0;
      axisStore[0].pending=axisStore[1].pending=0;
      gripFeedback.used=0;
      noticef("CRC8 drivers ready");
      return true;
    }
    delay(150);
  }
  return false;
}

void setReferenceLostHandler(void (*handler)(uint8_t axis)) {referenceLostHandler=handler;}
void setStallHandler(void (*handler)(uint8_t axis)) {stallHandler=handler;}
void setMoveRejectedHandler(void (*handler)(uint8_t axis)) {moveRejectedHandler=handler;}
void setStopRejectedHandler(void (*handler)(uint8_t axis)) {stopRejectedHandler=handler;}
void setGripperStallHandler(void (*handler)(uint8_t flags)) {gripperStallHandler=handler;}
void setRetryGate(bool (*gate)()) {retryGate=gate;}
}
