#pragma once
#include <Arduino.h>
#include "config.h"

// 一台张大头驱动器的反馈与配置状态（M1/M2 各一份）。
struct Axis {
  Axis(Uart* serial,uint8_t number):port(serial),index(number) {}
  Uart *port;
  uint8_t index;
  uint8_t frame[24]={},used=0,expected=0,pending=0,timeouts=0;
  uint32_t lastByteMs=0,pendingMs=0,positionMs=0,statusMs=0,speedMs=0;
  uint32_t rxBytes=0,queriesSent=0,txBytes=0,positionReplies=0,statusReplies=0,badChecksum=0;
  uint32_t commandReplies=0;
  uint8_t lastFlags=0,lastCmdResult=0xFF;
  uint8_t clearResult=0xFF;
  uint8_t homeFlags=0xFF,homeConfigAck=0xFF,homeStartAck=0xFF,homeMotionFlags=0xFF;
  uint8_t currentLimitAck=0xFF,rearAck=0xFF;
  uint32_t homeFlagsMs=0;
  uint16_t seekCurrentMa=0;
  bool seekCurrentValid=false;
  uint8_t homingParam[18]={};
  bool homingParamValid=false;
  uint8_t rearAngleRaw[2]={0,0};
  bool rearAngleValid=false;
  int16_t speedNowRpm=0;
  int64_t raw=0,origin=0;
  int64_t positionCandidate=0;
  uint32_t positionCandidateMs=0;
  uint32_t positionRejects=0;
  bool positionCandidatePending=false;
  int32_t targetPulse=0;
  bool baseline=false,enabled=false,reached=false,stall=false,accepted=false,clearAck=false;
};

// 夹爪驱动器的原始反馈（应用层据此换算位置/开度与夹持状态）。
struct GripperFeedback {
  uint8_t frame[8]={},used=0,expected=0,lastResult=0xFF;
  uint32_t lastByteMs=0,badFrames=0;
  int32_t position=0,positionError=0,pulseCount=0;
  uint32_t positionMs=0,errorMs=0,currentMs=0,flagsMs=0,speedMs=0,pulseMs=0;
  int16_t speedNowRpm=0;
  uint16_t phaseCurrentMa=0;
  uint8_t flags=0,lastCommand=0,homeFlags=0;
  uint32_t homeFlagsMs=0,lastMs=0,ackCount=0,positionReplies=0,rxBytes=0;
  uint16_t positionRejects=0;
};

namespace Zdt {
constexpr uint8_t kAxisCount=2;
using YieldFn=void(*)(uint32_t);
using CancelFn=bool(*)();

Axis (&axes())[2];
GripperFeedback& gripper();
void begin();

// --- M1/M2 协议 ---
void serviceAxis(Axis& a);
void acceptAxisByte(Axis& a,uint8_t value);
void consumeAxisFrame(Axis& a);
void queryAxis(Axis& a,uint8_t code);
void sendQuery(uint8_t motor,uint8_t code);
bool sendPosition(Axis& a,int32_t delta,uint16_t speed);
void serviceQueries();
void resetQueryTimer(uint32_t whenMs);
void stopAxes(bool flush=false);
void interruptAxes(bool flush=true);
void requestClearAxes();
void sendClosedLoopCurrent(uint16_t milliamps);
void resetCurrentAck();
void sendClosedLoopCurrentTo(uint8_t motor,uint16_t milliamps);
void sendRearAngle(uint16_t tenthsDeg);
void sendHomeStart(uint8_t motor,bool syncStart);
void sendSyncHoming();
void queryCurrentAxes();
void sendHomeConfig(uint8_t motor,uint8_t direction,uint16_t speedRpm,
                    uint16_t detectRpm,uint16_t detectMa,uint16_t detectMs,
                    uint32_t timeoutMs);
void clearLatchedStall(const char* why);
bool ensureCrc8();                                // 把 M1/M2/夹爪的通讯校验方式设为 CRC8 并写入驱动器

// --- 夹爪协议 ---
void serviceGripperRx();
void serviceGripperQueries(bool moving);
void sendGripperMoveFrame(bool reverse,uint32_t count,uint16_t speed,
                          uint8_t mode=C::gripperModeRelative);
void sendGripperCurrent(uint16_t milliamps);
bool decodeGripperSigned(int32_t& output);
void queryGripper(uint8_t code);
void stopGripper(bool flush=false);
void interruptGripper(bool flush=true);
void clearGripperFault(bool flush=true);
void enableGripper(bool flush=true);
void sendGripperRearAngle(uint16_t tenthsDeg);
void sendGripperHomeConfig(uint16_t detectMa,uint32_t timeoutMs);
enum class GripSetting : uint8_t { Current, ClearFault, Enable, RearAngle, HomeStart };
// 发送一条设置命令并等待应答（0x02 成功，0xFF 超时/取消）。
uint8_t sendGripperSetting(GripSetting setting,uint16_t arg,uint32_t timeoutMs,
                           YieldFn yield=nullptr,CancelFn cancel=nullptr);
uint8_t sendGripperHomingConfigSetting(uint16_t detectMa,uint32_t homingTimeoutMs,
                                       uint32_t replyTimeoutMs,YieldFn yield=nullptr,
                                       CancelFn cancel=nullptr);
uint8_t gripSettingCommand(GripSetting setting);

// 上层注入的事件回调（驱动不直接依赖应用或顶层）。
void setReferenceLostHandler(void (*handler)(uint8_t axis));
void setStallHandler(void (*handler)(uint8_t axis));
void setMoveRejectedHandler(void (*handler)(uint8_t axis));
void setStopRejectedHandler(void (*handler)(uint8_t axis));
void setGripperStallHandler(void (*handler)(uint8_t flags));
void setRetryGate(bool (*gate)());
}
