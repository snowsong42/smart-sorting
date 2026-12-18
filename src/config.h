#pragma once
#include <Arduino.h>
#include "common/types.h"

namespace C {
// ===== 启动设置 =====
// true 上电自动回零，false 等待串口 home。
inline bool autoHomingOnBoot = true;
// true 首次回零后自动分拣一批，false 等待串口 omega。
inline bool autoOmegaAfterHome = false;
// 电机与屏幕 UART。
constexpr uint32_t baud=115200;
constexpr uint32_t bootHomingDelayMs=2000;
// REAL 屏幕亮度。
constexpr uint16_t screenBrightnessNormal=45;
constexpr bool homeScreenDim=true;
constexpr uint16_t screenBrightnessHoming=10;

// ===== CoreXY 运动 =====
constexpr uint8_t address=1, checksum=0x6B, acceleration=10;
constexpr uint16_t speedRpm=100;
constexpr bool reversePositive[2]={false,false};
constexpr int32_t pulsesPerRev=3200, encoderPerRev=65536;
constexpr int32_t travelTenthsPerRev=450;
constexpr int16_t defaultXMaxTenths=1620, defaultYMaxTenths=2000;
constexpr int16_t maxDisplayedTenths=9999;
constexpr int16_t parkXTenths=1500, parkYTenths=50;
constexpr uint16_t normalCurrentMa=3000;
constexpr uint32_t replyTimeoutMs=250, freshMs=1800;
constexpr uint32_t uartQuietMs=350;
constexpr uint32_t stopTimeoutMs=1500;
constexpr int32_t positionTolerancePulses=16;
constexpr uint32_t moveSettleDoneMs=1500;
constexpr uint32_t moveTimeoutSettleGraceMs=500;
constexpr int64_t moveSettleDeadbandCounts=32;
constexpr uint32_t moveToleranceSettleMs=250;

// ===== CoreXY 回零 =====
constexpr uint16_t homingSpeedRpm=20;
constexpr uint16_t homingDetectSpeedRpm=10;
constexpr uint16_t homingDetectCurrentMa=800;
constexpr uint16_t homingDetectMs=30;
constexpr bool homingCurrentLimitEnabled=true;
constexpr uint16_t homingCurrentLimitMa=1100;
constexpr uint32_t homingCurrentSettleMs=1000;
constexpr bool homingFastContact=false;
constexpr uint32_t homingFastContactBlankMs=400;
constexpr uint32_t homingPeerWaitMs=800;
constexpr uint32_t homingDriverTimeoutMs=25000;
constexpr uint32_t homingSeekTimeoutMs=20000;
constexpr uint32_t homingSeekFallbackMs=1500;
constexpr uint32_t homingAxisPauseMs=600;
constexpr uint32_t homingZeroSettleMs=250;
constexpr uint32_t homingZeroSampleGapMs=120;
constexpr int64_t homingZeroStableCounts=6;
constexpr uint32_t homingRestSettleMs=2000;
constexpr uint32_t homingRestSettleTimeoutMs=3000;
constexpr uint32_t homingReadyGateMs=800;
constexpr bool homingSyncStart=false;
constexpr uint16_t homingRearAngleX10=10;
constexpr uint32_t homeStepRetreat=1, homeStepXSeek=2, homeStepBetween=3,
                   homeStepYSeek=4, homeStepDone=5;

// ===== 夹爪运动 =====
constexpr uint16_t gripperSpeedRpm=50;
constexpr uint8_t gripperAcceleration=10;
constexpr bool gripperUpReverse=false;
constexpr uint8_t gripperModeRelative=0x02;
constexpr int32_t gripAbsoluteTolerancePulses=20;
constexpr uint16_t gripCloseCurrentMa=800;
constexpr uint16_t gripHoldCurrentMa=800;
constexpr int32_t gripStrokePulses=7600;
// 相对夹爪工作基准的脉冲数。
constexpr int32_t gripClosedNetPulses=0;
constexpr int32_t gripOpenNetPulses=2600;
constexpr int32_t stagePickOpenExtraPulses=400;
constexpr int32_t gripOpeningOvershootPulses=100;
constexpr int32_t gripMaxPosCounts=400000;
constexpr int32_t gripMaxJumpCounts=200000;
constexpr int32_t gripNearClosedMarginPulses=100;
constexpr uint32_t gripChunkPulses=1200;
constexpr uint16_t gripCoarseChunkPulses=2000;
constexpr uint16_t gripFinePulses=900;
constexpr uint16_t gripFineSpeedRpm=40;
constexpr uint16_t gripOpenChunkPulses=4000;
constexpr uint16_t gripCloseSpeedRpm=110;
constexpr uint16_t gripRetractSpeedRpm=150;
constexpr uint16_t gripOpenSpeedRpm=150;
constexpr uint32_t gripStepSettleMs=120;
constexpr uint32_t gripPollMs=40;
constexpr uint32_t gripBusIdleMs=40;
constexpr uint32_t gripAckWaitMs=60;
constexpr uint8_t gripSendTries=3;
constexpr uint32_t gripStepObserveMs=900;
constexpr int32_t gripStepMovedCounts=64;
constexpr uint8_t gripSilentSteps=4;
constexpr int32_t gripForcePushPulses=100;
constexpr int32_t gripForceOvertravelPulses=600;
constexpr uint32_t gripSqueezeTimeoutMs=45000;
constexpr int32_t gripMinTravelCounts=2048;

// ===== 夹爪回零 =====
constexpr uint16_t gripHomeCurrentMa=350;
constexpr uint16_t gripHomeDetectMa=260;
constexpr uint16_t gripBootRetryDetectMa=220;
constexpr uint32_t gripBootStillMs=1000;
constexpr uint32_t gripBootRetryMs=500;
constexpr uint16_t gripHomeRpm=30;
constexpr uint16_t gripHomeOpenRpm=50;
constexpr uint32_t gripHomeSeekMs=9000;
constexpr uint32_t gripHomeTimeoutMs=60000;

// ===== Z 轴动作 =====
// Z 脉宽单位为 μs，越小位置越高。
constexpr int16_t servoStartUs=1150;
constexpr int16_t servoUpLimitUs=1250;
constexpr int16_t zProbeStepUs=20;
constexpr uint32_t zProbeDwellMs=60;
constexpr int16_t zProbeMaxUs=2000;
constexpr int16_t zEdgeProbeMaxUs=2000;
constexpr int16_t zProbeBackoffUs=10;
constexpr int16_t servoRaiseStepUs=10;
constexpr uint32_t servoRaiseDwellMs=12;
constexpr uint32_t servoRaiseMs=150;
constexpr int16_t zLiftFreeNudgeUs=30;
constexpr uint32_t zLiftFreeNudgeMs=60;
constexpr uint32_t zLiftFreeSettleMs=80;
constexpr uint32_t zLiftTimeoutMs=2400;
constexpr uint8_t touchIgnoreMask=0x00;

// ===== 抓取与投放 =====
constexpr int16_t zPreOpenUs=1450, zEdgePreOpenUs=1350;
constexpr float zEdgeMarginMm=10.0f;
constexpr int16_t pickPreOpenUs(float xMm,float yMm) {
  return xMm<=zEdgeMarginMm || yMm<=zEdgeMarginMm ? zEdgePreOpenUs : zPreOpenUs;
}
constexpr uint32_t zPreOpenHoldMs=120;
constexpr uint32_t zPreOpenSettleMs=150;
constexpr uint32_t pickDropMs=500;

// ===== 复检台 =====
constexpr int16_t stageXTenths=1500, stageYTenths=1950;
constexpr int16_t stageViewXTenths=600;
constexpr int16_t stageReleaseUs=1250;
constexpr int16_t stagePickMaxUs=1520;
constexpr uint16_t stageRetractChunk=2400;
constexpr uint32_t inspectionSettleMs=2000;
constexpr uint32_t inspectionSearchBudgetMs=6000;

// ===== 5 号盒推入 =====
// 只有 5 号盒（蓝圆柱）在二次识别后改为推入：先高位到起点，降到推入高度，
// 再沿 Y=195（与复检台相同的既有路径）向 +X 推到终点。
// omegaRoutes[4] 的坐标仍用于分类映射，但不再用于投放。
constexpr uint8_t omegaPushBox=5;
constexpr int16_t box5PushStartXTenths=1000;
constexpr int16_t box5PushYTenths=1950;
constexpr int16_t box5PushEndXTenths=1600;
constexpr int16_t box5PushUs=1700;
// 低位推块使用较慢速度；只允许走 box5PushStartX→box5PushEndX 的 +X 直线。
constexpr uint16_t box5PushSpeedRpm=40;

// ===== 储物盒坐标 =====
struct OmegaRoute {uint8_t color,shape;int16_t xTenths,yTenths;};
// 颜色 1 红 2 蓝，形状 1 长方体 2 圆柱 3 五棱柱，XY 单位 0.1 mm。
constexpr OmegaRoute omegaRoutes[]={
  {1,1,1500,  50},
  {1,2,1500, 600},
  {1,3,1500,1300},
  {2,1, 900,1950},
  {2,2, 240,1950},
  {2,3,   0,1950},
};
constexpr uint8_t omegaBoxCount=sizeof(omegaRoutes)/sizeof(omegaRoutes[0]);
constexpr uint8_t omegaExpectedPerBox=2;
constexpr uint8_t omegaBatchSize=omegaBoxCount*omegaExpectedPerBox;

// ===== 相机识别 =====
constexpr uint32_t cameraSceneTimeoutMs=8000;
constexpr uint32_t cameraInspectTimeoutMs=4000;
constexpr uint32_t cameraLightSettleMs=120;
constexpr uint32_t cameraTrayVerifyMs=3000;
constexpr uint32_t cameraSilentRetryMs=1200;
constexpr uint32_t cameraSilentAgeMs=800;
constexpr uint32_t cameraRetryGapMs=120;

// ===== 灯带 =====
constexpr uint16_t stripPixelCount=120;
constexpr uint8_t stripIdleLevel=64;
constexpr uint8_t stripTrayLevel=64;
constexpr uint8_t stripCam2Level=24;
constexpr uint8_t stripMeterScale=48;
constexpr uint8_t stripMeterCap=24;
constexpr uint8_t stripMeterPixels=12;
constexpr uint32_t stripRestoreDelayMs=400;

// ===== 超时与重试 =====
constexpr uint32_t omegaStopForceMs=6000;
constexpr uint8_t cameraMaxSceneRetries=2;
constexpr uint8_t pickRetryLimit=1;

// ===== 参数校验 =====
static_assert(servoStartUs < servoUpLimitUs && servoUpLimitUs < zProbeMaxUs,
              "Z clearance outside travel");
static_assert(gripClosedNetPulses<=0 && gripOpenNetPulses>0 &&
              gripOpenNetPulses-gripClosedNetPulses<=gripStrokePulses,
              "gripper limits outside stroke");
static_assert(servoStartUs < zEdgePreOpenUs && zEdgePreOpenUs < zPreOpenUs &&
              zPreOpenUs < zProbeMaxUs, "tray pre-open outside Z travel");
static_assert(zPreOpenUs<zEdgeProbeMaxUs && zEdgeProbeMaxUs<=zProbeMaxUs,
              "edge tray depth outside Z travel");
static_assert(stageReleaseUs>servoStartUs && stageReleaseUs<=zProbeMaxUs,"stage Z out of range");
static_assert(stagePickMaxUs>stageReleaseUs && stagePickMaxUs<=zProbeMaxUs,
              "stage pick Z out of range");
static_assert(stageViewXTenths>=0 && stageViewXTenths<stageXTenths,"stage must retreat toward X=0");
static_assert(omegaBoxCount==6 && omegaBatchSize==12,"REAL screen requires 6 bins and 12 items");
static_assert(omegaPushBox>=1 && omegaPushBox<=omegaBoxCount,"box 5 push number invalid");
static_assert(box5PushStartXTenths>=0 && box5PushStartXTenths<box5PushEndXTenths &&
              box5PushEndXTenths<=defaultXMaxTenths,"box 5 push X outside travel");
static_assert(box5PushYTenths>=0 && box5PushYTenths<=defaultYMaxTenths,
              "box 5 push Y outside travel");
static_assert(box5PushYTenths==stageYTenths,
              "box 5 push must stay on the existing stage Y path");
static_assert(box5PushUs>servoUpLimitUs && box5PushUs<=zProbeMaxUs,
              "box 5 push Z outside push range");
}
