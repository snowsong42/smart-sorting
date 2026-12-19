#pragma once
#include "config.h"
#include "app/grip_seek.h"

// XY 寻边的子状态（沿用原数值，便于状态行排查）。
enum HomeStage : uint8_t {
  HomeIdle=0,HomeWaitFeedback,HomeConfigureM1,HomeConfigureM2,
  HomeStartM2,HomeSeeking,HomeStopping,HomeReadPosition,
  HomePauseAxes,HomeWaitPeer,HomeRestSettle
};

// 统一回零接口：XY 与夹爪各有一套子状态机，由同一模块调度。
namespace Homing {
enum class Source : uint8_t { Manual, Boot, AfterDrop };
enum class Stage : uint8_t { Idle, Xy, Gripper, Done, Failed, Stopped };
bool start();        // 整机：先 XY，再夹爪
bool startXY();
bool startGripper(Source source=Source::Manual,bool probeCurrent=false,int32_t openPulses=0);
SeekOutcome lastGripperSeekOutcome();  // 最近一次夹爪寻挡的退出原因（供上层决定重试）
void resetGripperBootRetry();          // 新的上电/home 周期开始时清空软阈值重试上下文
void service();
void stop();
bool active();
bool completed();
bool failed();
Stage stage();
HomeStage xyStage();
bool xyActive();
uint32_t homeStep();
}

void stopHoming(bool failed,FaultReason reason,const char* why);
void cancelHomingRetry();
void requestHoming();
uint16_t normalMaNow();
void setHomeStep(uint32_t step);
void finishHomingSave();
void finishHomingRest();
void contactStop(uint32_t now,uint8_t motor,const char* reason);
void serviceHomePeerWait(uint32_t now);
void serviceHoming();

bool homingRetryPending();
bool applyClosedLoopCurrent(uint16_t milliamps,uint32_t waitMs);
bool applyRearAngle(uint16_t tenthsDeg,uint32_t waitMs);
