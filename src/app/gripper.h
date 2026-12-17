#pragma once
#include "config.h"

bool gripBaseKnown();
bool gripHolding();
int32_t gripperSentNet();
uint32_t gripperReadyMs();
int32_t gripperBaseRaw();
int32_t gripMinPulses();
int32_t gripMaxPulses();
uint16_t gripCurrentOverrideMa();
uint16_t gripHoldOverrideMa();
uint16_t gripCurrentSetMa();
bool gripGestureRunning();
uint8_t gripBootStep();
bool gripperZeroValid();
bool gripMotionRunning();

void setGripBaseKnown(bool value);
void setGripHolding(bool value);
void setGripperSentNet(int32_t value);
void setGripperReadyMs(uint32_t value);
void setGripperBaseRaw(int32_t value);
void setGripMinPulses(int32_t value);
void setGripMaxPulses(int32_t value);
void setGripCurrentOverrideMa(uint16_t value);
void setGripHoldOverrideMa(uint16_t value);
void setGripCurrentSetMa(uint16_t value);
void setGripGestureRunning(bool value);
void setGripperZeroValid(bool value);

bool homeGripper(bool probeCurrent=false,int32_t openPulses=0);
bool homeGripperAtBoot();
bool homeGripperAfterDrop();
bool gripHomeInProgress();
void cancelGripperHome();
bool gripActionAborted();
int32_t countsToPulses(int64_t counts);
bool gripStoppedAt(int32_t& position,uint32_t timeout=600);
bool readGripRaw(int32_t& raw);
bool syncGripNet();
bool gripperAtWorkingBase();
bool moveGripToRaw(int32_t target,uint16_t speed,bool allowParallel=false,bool stageRetract=false);
void stopGripper();
bool moveGripperCount(bool up,uint16_t count);
int32_t inspectionOpeningPulses();
bool gripGoto(int32_t target,bool allowExtra=false);
bool gripNetSane();
bool readGripFollowingPulses(int32_t& pulses,uint32_t since);
bool gripPreOpenToMax();
struct GripStepObserved {
  bool sent;
  bool accepted;
  bool acked;
  uint8_t result;
  uint8_t tries;
  uint16_t ma;
  bool currentFresh;
  int32_t travel;
  uint32_t ms;
};
GripStepObserved gripperStepObserve(bool up,uint16_t pulses,uint16_t speed=C::gripperSpeedRpm,
                                     bool sampleCurrent=false,bool retry=true);
void serviceGripperMotion();
void releaseGripHold();
void gripIdle(uint32_t ms);
void gripRecoverDrive();
uint16_t gripCloseMaNow();
uint16_t gripHoldMaNow();
void requestGripperBoot();
void serviceGripperBoot();
bool gripCloseUntilStall();
void registerGripperDriverHandlers();
