#pragma once
#include "config.h"
#include "common/math_utils.h"
#include "drivers/zdt.h"

struct Calibration {int32_t xMax=0,yMax=0;};

struct Motion {
  bool running=false,stopping=false,active[2]={false,false};
  bool jog=false;
  // 低位推块运动：禁止 serviceMotion 的自动补发/续推。
  bool push=false;
  uint32_t startedMs=0,timeoutMs=0,stopStartedMs=0;
  uint32_t commandRepliesAtStart[2]={0,0};
  int32_t startPulse[2]={0,0};
  bool retried[2]={false,false};
  int64_t settleRaw[2]={0,0};
  uint32_t tolSinceMs=0;
  uint32_t lastMoveMs=0;
  bool noAckLogged=false;
};

// 顶层到应用层的只读查询与命令回调。主循环启动时注入，应用层不直接依赖顶层。
namespace Runtime {
using Query=bool(*)();
using TravelTargetSetter=void(*)(int32_t,int32_t);
void setQueries(Query competitionActive,Query competitionAborted,
                Query startupStopped,Query startupBusy);
void setRecoveryQuery(Query recoveryPending);
void setTravelTargetSetter(TravelTargetSetter setter);
bool active();
bool aborted();
bool stopped();
bool busy();
bool recoveryPending();
void setTravelTarget(int32_t x,int32_t y);
}

const Motion& gantryMotion();
const Calibration& gantryCalibration();
bool gantryFault();
FaultReason gantryFaultReason();
Status gantryStatus();
void gantrySetFault(FaultReason reason);
void gantryClearFault();
void gantrySetStatus(Status value);
void gantrySetLimits(int32_t xMax,int32_t yMax);
void gantryInvalidateZeros();
void gantrySetXZero(int64_t value);
void gantrySetYZero(int64_t value);
bool gantryXZeroValid();
bool gantryYZeroValid();
int64_t gantryXZero2();
int64_t gantryYZero2();
uint16_t gantryXyCurrentOverride();
void gantrySetXyCurrentOverride(uint16_t value);

int32_t motorPos(const Axis& a);
int32_t x2();
int32_t y2();
int32_t xSteps();
int32_t ySteps();
int16_t toTenths(int32_t steps);
int32_t toSteps(int16_t tenths);
bool fresh(const Axis& a);
bool feedbackReady();
bool stationary();
void updateStatus();
bool calibrated();
void sendStop(bool includeGripper=true);
void failMotion(FaultReason reason);
void abortMotion(const char* why);
void stopMotion();
bool startMotorMove(int32_t d0,int32_t d1,uint16_t speedRpm=C::speedRpm);
// 仅用于 5 号盒推入：要求已处于指定起点、推入高度且空爪在基准，只允许 +X 单段运动。
bool startBox5PushMove(int32_t targetX);
bool moveCartesian(int32_t x,int32_t y);
void jog(int8_t axis,int8_t direction,int16_t tenths);
void tenthsText(char* out,size_t n,int32_t steps);
void serviceMotion();
void serviceQueries();
bool readyForXyMove();
void registerDriverHandlers();
void handleReferenceLost(uint8_t axis);
void handleStall(uint8_t axis);
void handleMoveRejected(uint8_t axis);
void handleStopRejected(uint8_t axis);
