#pragma once                                    // 只包含一次
#include <Arduino.h>                            // 平台基础类型
#include "common/types.h"                       // 跨模块类型（FaultReason 等）

namespace C {                                   // 用户参数命名空间
// ===== 启动设置 =====
inline bool autoHomingOnBoot = true;            // 上电自动回零（false 等串口 home）
inline bool autoOmegaAfterHome = false;         // 回零后自动跑一批（false 等串口 omega）
constexpr bool hostFeedback = false;            // 上位机反馈总开关（false 比赛静默，true USB 调试）
constexpr uint32_t diagXyPeriodMs=100;          // 调试版 XY 快照最短间隔（ms）
constexpr uint32_t diagRetryMs=5;               // USB 拥塞时诊断重试间隔（ms）
constexpr uint32_t baud=115200;                 // 电机/屏幕/夹爪串口波特率
constexpr uint32_t bootHomingDelayMs=2000;      // 上电等驱动器初始化的延时（ms）
constexpr uint16_t screenBrightnessNormal=45;   // 正常屏幕亮度
constexpr bool homeScreenDim=true;              // 回零时是否降屏亮
constexpr uint16_t screenBrightnessHoming=10;   // 回零时的屏幕亮度

// ===== CoreXY 运动 =====
constexpr uint8_t address=1;                    // 驱动器地址（三台都是 1）
constexpr uint8_t acceleration=10;              // 0xFD 加减速档位
constexpr uint16_t speedRpm=100;                // 普通 XY 移动速度（RPM）
constexpr bool reversePositive[2]={false,false}; // M1/M2 正方向取反
constexpr int32_t pulsesPerRev=3200;            // 每圈输入脉冲（16 细分）
constexpr int32_t encoderPerRev=65536;          // 每圈编码器计数
constexpr int32_t travelTenthsPerRev=450;       // 每电机一圈的行程（0.1 mm，45 mm）
constexpr int16_t defaultXMaxTenths=1620;       // X 行程上限（0.1 mm，162 mm）
constexpr int16_t defaultYMaxTenths=2000;       // Y 行程上限（0.1 mm，200 mm）
constexpr int16_t maxDisplayedTenths=9999;      // 界面坐标显示上限（0.1 mm）
constexpr int16_t parkXTenths=1500;             // 待机点 X（0.1 mm，150 mm）
constexpr int16_t parkYTenths=50;               // 待机点 Y（0.1 mm，5 mm）
constexpr uint16_t normalCurrentMa=3000;        // 普通移动闭环限流（mA）
constexpr uint32_t replyTimeoutMs=250;          // 查询/指令应答超时（ms）
constexpr uint32_t freshMs=1800;                // 反馈新鲜度（ms），超时算陈旧
constexpr uint32_t uartQuietMs=350;             // 发位置帧前等线上安静（ms）
constexpr uint32_t stopTimeoutMs=1500;          // 发停止后确认停稳的超时（ms）
constexpr int32_t positionTolerancePulses=16;   // XY 到位判定容差（脉冲）
constexpr uint32_t moveSettleDoneMs=1500;       // 移动后需静止的时间（ms）
constexpr uint32_t moveTimeoutSettleGraceMs=500; // 超时后的额外等待（ms）
constexpr int64_t moveSettleDeadbandCounts=32;  // 判静止的漂移死区（编码器计数）
constexpr uint32_t moveToleranceSettleMs=250;   // 进入容差后保持的时间（ms）

// ===== CoreXY 回零 =====
constexpr uint16_t homingSpeedRpm=20;           // 寻边速度（RPM）
constexpr uint16_t homingDetectSpeedRpm=10;     // 撞挡判定：转速低于此值（RPM）
constexpr uint16_t homingDetectCurrentMa=800;   // 撞挡判定：相电流高于此值（mA）
constexpr uint16_t homingDetectMs=30;           // 撞挡判定：持续时间（ms）
constexpr bool homingCurrentLimitEnabled=true;  // 回零期间是否降低限流
constexpr uint16_t homingCurrentLimitMa=1100;   // 回零期间限流（mA）
constexpr uint32_t homingCurrentSettleMs=1000;  // 限流生效后的等待（ms）
constexpr bool homingFastContact=false;         // 堵转标志直接当接触（默认关）
constexpr uint32_t homingFastContactBlankMs=400; // 判定接触前屏蔽多久（ms）
constexpr uint32_t homingPeerWaitMs=800;        // 等另一台停下的超时（ms）
constexpr uint32_t homingDriverTimeoutMs=25000; // 驱动器回零超时（ms）
constexpr uint32_t homingSeekTimeoutMs=20000;   // 寻边阶段总超时（ms）
constexpr uint32_t homingSeekFallbackMs=1500;   // 同步启动回退到立即触发的门限（ms）
constexpr uint32_t homingAxisPauseMs=600;       // 阶段切换前的停顿（ms）
constexpr uint32_t homingZeroSettleMs=250;      // 接触后等位置稳定的时间（ms）
constexpr uint32_t homingZeroSampleGapMs=120;   // 零点两次采样的间隔（ms）
constexpr int64_t homingZeroStableCounts=6;     // 零点允许的编码器抖动（计数）
constexpr uint32_t homingRestSettleMs=2000;     // 回零后等静止的时间（ms）
constexpr uint32_t homingRestSettleTimeoutMs=3000; // 回零后等待的超时（ms）
constexpr uint32_t homingReadyGateMs=800;       // 回零前等驱动就绪的时间（ms）
constexpr bool homingSyncStart=false;           // 两台同步触发回零
constexpr uint16_t homingRearAngleX10=10;       // 回零后回退角（0.1°，1.0°）
constexpr uint32_t homeStepRetreat=1;           // 回零步骤：先退让
constexpr uint32_t homeStepXSeek=2;             // 回零步骤：X 寻边
constexpr uint32_t homeStepBetween=3;           // 回零步骤：X/Y 之间
constexpr uint32_t homeStepYSeek=4;             // 回零步骤：Y 寻边
constexpr uint32_t homeStepDone=5;              // 回零步骤：完成

// ===== 夹爪运动 =====
constexpr uint16_t gripperSpeedRpm=50;          // 夹爪默认移动速度（RPM）
constexpr uint8_t gripperAcceleration=10;       // 夹爪加减速档位
constexpr bool gripperUpReverse=false;          // 夹爪张开方向取反
constexpr uint8_t gripperModeRelative=0x02;     // 0xFD 相对模式
constexpr int32_t gripAbsoluteTolerancePulses=20; // 绝对定位到位容差（脉冲）
constexpr uint16_t gripCloseCurrentMa=800;      // 收拢/张开限流（mA）
constexpr uint16_t gripHoldCurrentMa=800;       // 夹住后的保持限流（mA）
constexpr int32_t gripStrokePulses=7600;        // 夹爪总行程上限（脉冲）
constexpr int32_t gripClosedNetPulses=0;        // 工作基准 = 闭合位（相对基准脉冲）
constexpr int32_t gripOpenNetPulses=3600;       // 常规最大张开（相对基准脉冲）
constexpr int32_t stagePickOpenExtraPulses=0;   // 复检台抓取额外张开（脉冲；0 = 与常规最大张开同值，现均为 3600）
constexpr int32_t gripOpeningOvershootPulses=100; // 张开目标允许的超调（脉冲）
constexpr int32_t gripMaxPosCounts=400000;      // 位置合理上限（编码器计数）
constexpr int32_t gripMaxJumpCounts=200000;     // 位置跳变确认门限（编码器计数）
constexpr int32_t gripNearClosedMarginPulses=100; // 接近闭合的判断余量（脉冲）
constexpr uint32_t gripChunkPulses=1200;        // 常规分块大小（脉冲）
constexpr uint16_t gripCoarseChunkPulses=2000;  // 距离大时的粗分块（脉冲）
constexpr uint16_t gripFinePulses=900;          // 接近目标后转慢速的门限（脉冲）
constexpr uint16_t gripFineSpeedRpm=40;         // 接近目标后的慢速（RPM）
constexpr uint16_t gripOpenChunkPulses=4000;    // 张开分块（脉冲）
constexpr uint16_t gripCloseSpeedRpm=110;       // 收拢速度（RPM）
constexpr uint16_t gripRetractSpeedRpm=150;     // 回退速度（RPM）
constexpr uint16_t gripOpenSpeedRpm=150;        // 张开速度（RPM）
constexpr uint32_t gripStepSettleMs=120;        // 每步到位后的确认时间（ms）
constexpr uint32_t gripPollMs=40;               // 每步轮询间隔（ms）
constexpr uint32_t gripBusIdleMs=40;            // 发帧前的总线安静时间（ms）
constexpr uint32_t gripAckWaitMs=60;            // 等 0xFD 应答的时间（ms）
constexpr uint8_t gripSendTries=3;              // 一步最多发几帧
constexpr uint32_t gripStepObserveMs=900;       // 一步观察的最长时间（ms）
constexpr int32_t gripStepMovedCounts=64;       // 判定“动了”的最小位移（计数）
constexpr uint8_t gripSilentSteps=4;            // 连续几步不动算停住
constexpr int32_t gripForcePushPulses=100;      // 每次顶进的量（脉冲）
constexpr int32_t gripForceOvertravelPulses=600; // 到尽头后最多超出（脉冲）
constexpr uint32_t gripSqueezeTimeoutMs=45000;  // 夹紧的总超时（ms）
constexpr int32_t gripMinTravelCounts=2048;     // 判定“有位移”的最小累计（计数）

// ===== 夹爪回零 =====
constexpr uint16_t gripHomeCurrentMa=400;       // 寻挡限流（mA，2026-12-21 C1：350→400，阈值仍 240）
constexpr uint16_t gripHomeDetectMa=240;        // 寻挡碰撞检测电流（mA，C2 实验）
constexpr uint16_t gripPickNoTravelMa=260;      // 正常抓取无位移判断电流（mA，独立于寻挡）
constexpr uint16_t gripBootRetryDetectMa=220;   // 开机重试的较软检测电流（mA）
constexpr uint32_t gripBootStillMs=1000;        // 寻挡时判停住的时间（ms）
constexpr uint32_t gripBootRetryMs=500;         // 开机寻挡重试间隔（ms）
constexpr uint16_t gripHomeRpm=30;              // 回零闭合速度（RPM）
constexpr uint16_t gripHomeOpenRpm=50;          // 回零后张开速度（RPM）
constexpr uint32_t gripHomeSeekMs=9000;         // 寻挡超时（ms）
constexpr uint32_t gripHomeTimeoutMs=60000;     // 回到基准的等待超时（ms）

// ===== Z 轴动作 =====
// Z 脉宽单位为 μs，越小位置越高。
constexpr int16_t servoStartUs=1580;             // 最高位/待机/抬起目标（µs，P2 行程下移）
constexpr int16_t servoUpLimitUs=1680;          // “已抬起、允许 XY”的上限（µs，=最高点+100）
constexpr int16_t zProbeStepUs=20;              // 下探每步脉宽（µs）
constexpr uint32_t zProbeDwellMs=60;            // 下探每步停留（ms）
constexpr int16_t zProbeMaxUs=2050;             // 托盘下探最低位（µs，2026-12-20 提高 50）
constexpr int16_t zEdgeProbeMaxUs=2000;         // 托盘贴边下探最低位（µs，2026-12-20 提高 50）
constexpr int16_t homingZUs=1680;               // 回零过程 Z 目标（µs，=最高点+100，比待机深 100）
constexpr int16_t zProbeBackoffUs=10;           // 接触后回退（µs）
constexpr int16_t servoRaiseStepUs=10;          // 抬起斜坡每步（µs）
constexpr uint32_t servoRaiseDwellMs=12;        // 抬起每步间隔（ms）
constexpr uint32_t servoRaiseMs=150;            // 抬起后的稳定等待（ms）
constexpr int16_t zLiftFreeNudgeUs=30;          // 到顶仍压着时的下点量（µs）
constexpr uint32_t zLiftFreeNudgeMs=60;         // 下点停留（ms）
constexpr uint32_t zLiftFreeSettleMs=80;        // 下点后回顶的等待（ms）
constexpr uint32_t zLiftTimeoutMs=2400;         // 抬起超时（ms）
constexpr uint8_t touchIgnoreMask=0x00;         // 屏蔽的触底位（0 = 不屏蔽）

// ===== 抓取与投放 =====
constexpr int16_t zPreOpenUs=1700;              // 托盘预张开高度（µs）
constexpr int16_t zEdgePreOpenUs=1700;          // 托盘贴边预张开高度（µs）
constexpr float zEdgeMarginMm=10.0f;            // 贴边判定距离（mm）
constexpr int16_t pickPreOpenUs(float xMm,float yMm) { // 按位置选预张开高度
  return xMm<=zEdgeMarginMm || yMm<=zEdgeMarginMm ? zEdgePreOpenUs : zPreOpenUs; // 贴边提前
}
constexpr uint32_t zPreOpenHoldMs=120;          // 预张开前的稳定（ms）
constexpr uint32_t zPreOpenSettleMs=150;        // 张开后的稳定（ms）
constexpr uint32_t pickDropMs=500;              // 放下张爪后的等待（ms）

// ===== 复检台 =====
constexpr int16_t stageXTenths=1350;            // 复检台 X（0.1 mm，135 mm）
constexpr int16_t stageYTenths=1950;            // 复检台 Y（0.1 mm，195 mm）
constexpr int16_t stageViewXTenths=600;         // 退让视野位 X（0.1 mm，60 mm）
constexpr int16_t stageReleaseUs=1750;          // 放件高度（µs）
constexpr int16_t stagePickMaxUs=1850;          // 复检台抓取下探上限（µs）
constexpr uint16_t stageRetractChunk=2400;      // 复检台退让时合爪分块（脉冲）
constexpr uint32_t inspectionSettleMs=2000;     // 识别后等多久再抓（ms）
constexpr uint32_t inspectionSearchBudgetMs=6000; // 复检不稳持续重扫的预算（ms）

// ===== 5 号盒推入 =====
// 二次识别分到 5 号盒的物块走推入路径（不再限定蓝圆柱：哪种类型动态分到 5 号盒就推哪种）。
// 高位到起点，降到推入高度，沿 Y=195（与复检台相同的路径）向 +X 推到终点。
constexpr uint8_t omegaPushBox=5;               // 推入的盒号
constexpr int16_t box5PushStartXTenths=1000;    // 推入起点 X（0.1 mm，100 mm）
constexpr int16_t box5PushYTenths=1950;         // 推入线 Y（0.1 mm，195 mm）
constexpr int16_t box5PushEndXTenths=1600;      // 推入终点 X（0.1 mm，160 mm）
constexpr int16_t box5PushUs=1800;              // 推入高度（µs，仅该路径，等比映射）
constexpr uint16_t box5PushSpeedRpm=40;         // 推入速度（RPM）

// ===== 储物盒坐标 =====
struct OmegaRoute {uint8_t color,shape;int16_t xTenths,yTenths;}; // 一个盒位：中心坐标（color/shape 见下）
// 盒号 = 下标 + 1，XY 单位 0.1 mm。
// 分盒不再按固定物体→固定盒：按本批首次识别到的颜色+形状顺序动态分配盒号（见 main.cpp）。
// color/shape 字段仅保留旧版固定映射的兼容数据，不参与当前分盒。
constexpr OmegaRoute omegaRoutes[]={
  {1,1,1500,  50}, // 1 红·长方体 (150.0, 5.0)
  {1,2,1500, 850}, // 2 红·圆柱 (150.0, 85.0)
  {1,3,1500,1400}, // 3 红·五棱柱 (150.0, 140.0)
  {2,1, 800,1950}, // 4 蓝·长方体 (80.0, 195.0)
  {2,2, 140,1950}, // 5 蓝·圆柱 (14.0, 195.0)，实际用推入
  {2,3,   0,1950}, // 6 蓝·五棱柱 (0.0, 195.0)
};
constexpr uint8_t omegaBoxCount=sizeof(omegaRoutes)/sizeof(omegaRoutes[0]); // 盒数（6）
constexpr uint8_t omegaExpectedPerBox=2;         // 每盒预计件数（超了只告警）
constexpr uint8_t omegaBatchSize=omegaBoxCount*omegaExpectedPerBox; // 整批件数（12）

// ===== 相机识别 =====
// Cam1 640×480，右下内角点为原点。2026-12-21 用标定台 8 个实测点仿射拟合（透视项为 0），
// 数据见 release/tool/session.json 与 docs/改动日志/29-标定台8点重新拟合Cam1映射.md。
constexpr float cam1OriginU=324.4494763317f, cam1OriginV=343.0951984439f;
constexpr float cam1Plane[3][2]={
  {-0.5720328625f,-0.0225264117f},
  {-0.0270458791f,-0.5752197973f},
  { 0.0f, 0.0f}
};
constexpr uint32_t cameraSceneTimeoutMs=8000;   // 托盘（Cam1）判超时（ms）
constexpr uint32_t cameraInspectTimeoutMs=4000; // 复检（Cam2）判超时（ms）
constexpr uint32_t cameraLightSettleMs=120;     // 开灯到发请求的等待（ms）
constexpr uint32_t cameraTrayVerifyMs=3000;     // 空台时等 Cam1 复核帧（ms）
constexpr uint32_t cameraSilentRetryMs=1200;    // 无回包多久重发（ms）
constexpr uint32_t cameraSilentAgeMs=800;       // 多久没新帧算静默（ms）
constexpr uint32_t cameraRetryGapMs=120;        // 重试请求的间隔（ms）

// ===== 灯带 =====
constexpr uint16_t stripPixelCount=120;         // 灯珠数量
constexpr uint8_t stripIdleLevel=64;            // 待机白光亮度
constexpr uint8_t stripTrayLevel=64;            // Cam1 补光亮度
constexpr uint8_t stripCam2Level=24;            // Cam2 补光亮度
constexpr uint8_t stripMeterScale=48;           // 电流指示条整条亮度刻度
constexpr uint8_t stripMeterCap=24;             // 电流指示条每色上限
constexpr uint8_t stripMeterPixels=12;          // 电流指示条占用的灯珠数
constexpr uint32_t stripRestoreDelayMs=400;     // 灯带恢复延时（ms）

// ===== 超时与重试 =====
constexpr uint32_t omegaStopForceMs=6000;       // omega stop 等收尾的强制超时（ms）
constexpr uint8_t cameraMaxSceneRetries=2;      // 相机场景重试次数上限
constexpr uint8_t pickRetryLimit=1;             // 取放重试次数上限

// ===== 参数校验 =====
static_assert(servoStartUs < servoUpLimitUs && servoUpLimitUs < zProbeMaxUs, // Z 抬起到最低位顺序
              "Z clearance outside travel");
static_assert(gripClosedNetPulses<=0 && gripOpenNetPulses>0 && // 基准与最大张开在行程内
              gripOpenNetPulses-gripClosedNetPulses<=gripStrokePulses,
              "gripper limits outside stroke");
static_assert(servoStartUs < zEdgePreOpenUs && zEdgePreOpenUs <= zPreOpenUs && // 预张开在行程内
              zPreOpenUs < zProbeMaxUs, "tray pre-open outside Z travel");
static_assert(zPreOpenUs<zEdgeProbeMaxUs && zEdgeProbeMaxUs<=zProbeMaxUs, // 贴边下探深度合理
              "edge tray depth outside Z travel");
static_assert(stageReleaseUs>servoStartUs && stageReleaseUs<=zProbeMaxUs, // 复检台放件高度合理
              "stage Z out of range");
static_assert(stagePickMaxUs>stageReleaseUs && stagePickMaxUs<=zProbeMaxUs, // 复检台抓取高度合理
              "stage pick Z out of range");
static_assert(stageViewXTenths>=0 && stageViewXTenths<stageXTenths, // 视野位在复检台左侧
              "stage must retreat toward X=0");
static_assert(omegaBoxCount==6 && omegaBatchSize==12, // REAL 屏需要 6 盒 12 件
              "REAL screen requires 6 bins and 12 items");
static_assert(omegaPushBox>=1 && omegaPushBox<=omegaBoxCount, // 推入盒号合法
              "box 5 push number invalid");
static_assert(box5PushStartXTenths>=0 && box5PushStartXTenths<box5PushEndXTenths && // 推入起点<终点
              box5PushEndXTenths<=defaultXMaxTenths,"box 5 push X outside travel");
static_assert(box5PushYTenths>=0 && box5PushYTenths<=defaultYMaxTenths, // 推入线在行程内
              "box 5 push Y outside travel");
static_assert(box5PushYTenths==stageYTenths, // 推入线走复检台同一 Y
              "box 5 push must stay on the existing stage Y path");
static_assert(box5PushUs>servoUpLimitUs && box5PushUs<=zProbeMaxUs, // 推入高度在 Z 行程内
              "box 5 push Z outside push range");
}                                   // namespace C
