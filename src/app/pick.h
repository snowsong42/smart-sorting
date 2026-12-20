#pragma once
#include "config.h"

void serviceWhileWaiting(uint32_t ms);
void serviceDiagnostics();
void serviceAll();
void gripWait(uint32_t ms);
bool waitForGantry(uint32_t limitMs);
bool waitGripperReady();
enum class PickSource { Tray, Inspection };
bool goToPoint(int32_t tx,int32_t ty);
bool parkMachine();
bool openGripperToBase(bool stageRetract=false);
bool recalibrateGrip(const char *reason);
enum class PickApproachFailure { None, PositionUnconfirmed, Standby };
struct PickCompletion {
  PickApproachFailure approachFailure=PickApproachFailure::None;
  bool liftFailed=false;
  bool graspFailed=false;
  bool gripCalibrationFailed=false;
  bool releaseUnconfirmed=false;
  bool openingFailed=false;
  bool gripperPositionInvalid=false;
  bool destinationMoveFailed=false;
  bool stageLowerFailed=false;
  bool stageLiftFailed=false;
  bool openedAtDrop=false;
  bool gripperHomeFailed=false;
  bool gantryParked=false;
};

// 只接收点位，不认识颜色/形状/盒号。每个动作可单独调用，动作顺序由顶层决定。
bool pickupTray(int32_t tx,int32_t ty,int16_t preOpenUs,PickCompletion& result);
bool placeOnStage(int32_t stageX,int32_t stageY,int32_t viewX,int32_t viewY,
                  PickCompletion& result);
bool pickupStage(int32_t tx,int32_t ty,PickCompletion& result);
bool placeInBox(int32_t dropX,int32_t dropY,PickCompletion& result);
bool returnStandby(int32_t parkX,int32_t parkY,PickCompletion& result);
// 仅由 5 号盒分支调用：在高位合爪，移动到起点，降到推入高度，沿 +X 推到终点。
// 该动作允许越过普通 1250 µs 横移限制，调用前必须已通过主流程的 5 号盒判定。
bool pushFromInspection(int32_t startX,int32_t y,int32_t endX);
bool ensureInspectionOpening();
