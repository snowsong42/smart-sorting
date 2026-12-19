#pragma once
// 夹爪寻挡判定器：只做决策不碰硬件，便于宿主端离线回放
// （tool/omega_test/grip_seek_test.cpp）。homing.cpp 的 seekClosedLimit 消费它。
#include "config.h"

namespace Homing {

// 寻挡的退出原因：区分后供上层决定是否重试，不要只看成败。
enum class SeekOutcome : uint8_t {
  Found,         // 0x04→0x03：驱动自行完成回零
  AlreadyClosed, // 未运行且 0x03：疑似上电前已在挡块
  NoProgress,    // 仍在回零但停滞超窗（1218 实测六次的路径）
  DriverFailed,  // 0x3B 失败位：回零失败/过热/过流
  StillHoming,   // 重发前驱动仍未退出上一轮回零
  SeekTimeout,   // 寻挡总超时
  Silent,        // 0x3B 无新鲜回包或配置/启动未获有效应答
  Cancelled      // STOP/人工取消
};

inline const char* seekOutcomeText(SeekOutcome outcome) {
  switch(outcome) {
    case SeekOutcome::Found: return "found";
    case SeekOutcome::AlreadyClosed: return "already_closed";
    case SeekOutcome::NoProgress: return "no_progress";
    case SeekOutcome::DriverFailed: return "driver_failed";
    case SeekOutcome::StillHoming: return "still_homing";
    case SeekOutcome::SeekTimeout: return "seek_timeout";
    case SeekOutcome::Silent: return "silent";
    case SeekOutcome::Cancelled: return "cancelled";
  }
  return "?";
}

// 相电流采样窗口（诊断用：样本数、最小/平均/峰值）。
struct CurrentSamples {
  uint32_t sum=0,count=0;
  uint16_t peak=0,min=0;
  void add(uint16_t ma) {
    sum+=ma;++count;
    if(ma>peak) peak=ma;
    if(count==1 || ma<min) min=ma;
  }
  uint32_t average() const {return count?sum/count:0;}
};

constexpr int16_t kGripContactRpm=5;  // 判定“贴挡/停住”的转速上限（RPM）

// 寻挡判定器。feedFlags 对应一次新鲜 0x3B 回包，feedMotion 对应一次
// 0x36/0x35/0x27 采样。阈值全部取自 config.h，单变量实验时集中调整。
struct GripSeekJudge {
  bool fromBoot=false;
  uint16_t detectMa=0;
  bool sawRunning=false,sawReply=false,stalled=false,softerRetry=false;
  uint32_t startMs=0,lastReplyMs=0,stillSinceMs=0,lastSampleMs=0;
  int32_t anchor=0;
  CurrentSamples stillCurrent;

  void begin(bool boot,uint16_t detect,uint32_t now) {
    fromBoot=boot;detectMa=detect;
    sawRunning=sawReply=stalled=softerRetry=false;
    startMs=lastReplyMs=now;stillSinceMs=lastSampleMs=0;
    anchor=0;stillCurrent=CurrentSamples{};
  }
  bool overallTimeout(uint32_t now,uint32_t seekMs) const {return now-startMs>=seekMs+400;}
  bool replyTimedOut(uint32_t now) const {return now-lastReplyMs>=400;}
  bool notRunningYet(uint32_t now) const {return !sawRunning && now-startMs>700;}
  bool sampleDue(uint32_t now) const {return now-lastSampleMs>=100;}
  void markSampled(uint32_t now) {lastSampleMs=now;}

  enum class Decision : uint8_t {Continue,Found,NoProgress,DriverFailed};
  Decision feedFlags(uint8_t homeFlags,uint32_t now) {
    sawReply=true;lastReplyMs=now;
    if(homeFlags&0x38) return Decision::DriverFailed;
    if(homeFlags&0x04) sawRunning=true;
    else if(sawRunning && (homeFlags&0x03)==0x03) return Decision::Found;
    if(fromBoot && stalled) {
      if(homeFlags&0x04) {
        // 停滞超窗且驱动仍在回零：记录是否够格进入一次较低阈值重试。
        const uint32_t avg=stillCurrent.average();
        softerRetry=detectMa==C::gripHomeDetectMa && stillCurrent.count>=4 &&
                    avg>=C::gripBootRetryDetectMa && avg<C::gripHomeDetectMa;
        return Decision::NoProgress;
      }
      stalled=false;
    }
    return Decision::Continue;
  }
  // positionFresh/speedFresh=false 表示该次查询没有新鲜回包，重置停滞窗口。
  void feedMotion(uint32_t now,int32_t position,int16_t rpm,uint16_t currentMa,
                  bool positionFresh,bool speedFresh,bool currentFresh) {
    if(!positionFresh || !speedFresh ||
       rpm>=kGripContactRpm || rpm<=-kGripContactRpm) {
      stillSinceMs=0;return;
    }
    if(!stillSinceMs || position-anchor>C::gripStepMovedCounts ||
       anchor-position>C::gripStepMovedCounts) {
      anchor=position;stillSinceMs=now;stillCurrent=CurrentSamples{};
    }
    if(currentFresh) stillCurrent.add(currentMa);
    stalled=now-stillSinceMs>=C::gripBootStillMs;
  }
  // 循环外的“已在挡块”快速分支：必须本次 0x9A 已应答、见过新鲜回包、未见运行。
  bool alreadyClosed(uint8_t homeFlags,bool startAcked,bool aborted) const {
    return !sawRunning && sawReply && startAcked && !aborted && (homeFlags&0x3F)==0x03;
  }
};
}