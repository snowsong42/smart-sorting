// 夹爪寻挡判定器离线回放：复现 1218 实测的六次提前退出，并覆盖
// 指引文档（docs/1218调优reboot流程（临时））A 节表格的用例：
// 阈值边界、晚完成、失败位、旧帧不认零、重试隔离。
#include <cassert>
#include <cstdio>
#include "app/grip_seek.h"

using namespace Homing;
using Decision=GripSeekJudge::Decision;

// 一次“驱动进入回零后静止贴挡”的采样序列：每 100ms 一个样本。
static void settleStill(GripSeekJudge& j,uint32_t fromMs,uint32_t toMs,uint16_t ma) {
  for(uint32_t t=fromMs;t<=toMs;t+=100) j.feedMotion(t,0,0,ma,true,true,true);
}

int main() {
  // 1. 复现实测：0x07 持续、位置近零、平均 270mA → 停滞超窗退出，
  //    且 270 ≥ 260 不进入软阈值重试（六次实测的路径）。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    assert(j.feedFlags(0x07,100)==Decision::Continue);
    assert(j.sawRunning);
    settleStill(j,200,1200,270);
    assert(j.stillCurrent.count==11 && j.stillCurrent.average()==270);
    assert(j.stalled);
    assert(j.feedFlags(0x07,1250)==Decision::NoProgress);
    assert(!j.softerRetry);
    assert(!j.alreadyClosed(0x07,true,false));  // 禁止直接置 BASE_OK
  }
  // 2a. 0.9s 完成（停滞窗口内）→ 正常 Found。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    j.feedFlags(0x07,100);
    settleStill(j,200,800,270);
    assert(!j.stalled);
    assert(j.feedFlags(0x03,900)==Decision::Found);
  }
  // 2b. 1.2s 才完成：窗口内未完成先触发 NoProgress（验证是否需要延长等待）。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    j.feedFlags(0x07,100);
    settleStill(j,200,1200,270);
    assert(j.stalled);
    assert(j.feedFlags(0x07,1250)==Decision::NoProgress);
  }
  // 3. 一直 0x03 / 旧帧 / 0x9A 无应答：缺少新证据不认零。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    assert(j.feedFlags(0x03,100)==Decision::Continue);
    assert(j.alreadyClosed(0x03,true,false));   // 新鲜回包 + 0x9A ACK
    assert(!j.alreadyClosed(0x03,false,false)); // 0x9A 无应答
    assert(!j.alreadyClosed(0x03,true,true));   // 已取消
  }
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    assert(!j.alreadyClosed(0x03,true,false));  // 旧帧：从未见过新鲜回包
    assert(!j.sawReply);
  }
  // 4. 软阈值重试的电流边界：220 ≤ 平均 < 240（寻挡阈值）且样本 ≥ 4。
  {
    const auto softer=[](uint32_t avgMa,uint32_t count) {
      GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
      j.feedFlags(0x07,100);
      for(uint32_t i=0;i<count;++i) j.stillCurrent.add(uint16_t(avgMa));
      j.stalled=true;
      assert(j.feedFlags(0x07,1250)==Decision::NoProgress);
      return j.softerRetry;
    };
    assert(!softer(219,4));
    assert(softer(220,4));
    assert(softer(239,4));
    assert(!softer(240,4));
    assert(!softer(270,4));
    assert(!softer(230,3));   // 样本数不足
  }
  // 5. 失败位：0x08 回零失败、0x10 过热、0x20 过流。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    j.feedFlags(0x07,100);
    assert(j.feedFlags(0x0B,200)==Decision::DriverFailed);
    j.begin(true,C::gripHomeDetectMa,300);
    j.feedFlags(0x07,400);
    assert(j.feedFlags(0x17,500)==Decision::DriverFailed);
    j.begin(true,C::gripHomeDetectMa,600);
    j.feedFlags(0x07,700);
    assert(j.feedFlags(0x27,800)==Decision::DriverFailed);
  }
  // 6. 中途停住/转速高/回包丢失/位置漂移：停滞窗口重置。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    j.feedFlags(0x07,100);
    settleStill(j,200,800,270);
    j.feedMotion(900,0,10,270,true,true,true);   // 转速仍高
    assert(!j.stalled && j.stillSinceMs==0);
    j.feedMotion(1000,0,0,270,true,true,true);
    j.feedMotion(1100,0,0,270,false,true,true); // 0x36 无新鲜回包
    assert(j.stillSinceMs==0);
    settleStill(j,1200,2200,270);
    assert(j.stalled);
    j.feedMotion(2300,100,0,270,true,true,true); // 漂移 100 counts
    assert(!j.stalled && j.stillSinceMs==2300);
  }
  // 7. 重试状态隔离：begin() 清空软阈值与全部状态。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    j.softerRetry=true; j.sawRunning=true; j.stalled=true;
    j.begin(true,C::gripHomeDetectMa,0);
    assert(!j.softerRetry && !j.sawRunning && !j.stalled && !j.sawReply);
  }
  // 8. Manual 分支不做停滞监测：fromBoot=false 时不触发 NoProgress。
  {
    GripSeekJudge j; j.begin(false,C::gripHomeDetectMa,0);
    j.feedFlags(0x07,100);
    j.stalled=true;  // 即使外部误置
    assert(j.feedFlags(0x07,1250)==Decision::Continue);
  }
  // 9. 超时与失联：总超时、0x3B 长时间无新鲜回包、未见运行。
  {
    GripSeekJudge j; j.begin(true,C::gripHomeDetectMa,0);
    assert(!j.overallTimeout(9399,C::gripHomeSeekMs));
    assert(j.overallTimeout(9400,C::gripHomeSeekMs));
    assert(!j.replyTimedOut(399));
    assert(j.replyTimedOut(400));
    assert(!j.notRunningYet(700));
    assert(j.notRunningYet(701));
  }
  std::puts("PASS grip seek judge replay");
  return 0;
}