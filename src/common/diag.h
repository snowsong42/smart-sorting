#pragma once
#include <stdint.h>

// 高密度诊断：仅调试版编译（比赛版全部空实现，零存储零开销）。
// 复用已到达的反馈记录紧凑快照，稍后分批发送；有界内存，
// 拥塞时先丢低优先级完整记录并报告丢弃数。禁止为诊断新增总线轮询。
namespace Diag {

// 夹爪寻挡快照（一次 0x36/0x35/0x27 采样到达后记录）。
// fresh 位 0/1/2 = 位置/转速/电流回包新鲜。
void gripSample(uint8_t source,uint8_t homeFlags,uint8_t flags,
                int32_t raw,int16_t rpm,uint16_t ma,uint8_t freshBits);
// 寻挡结束（含成功路径）：outcome 见 Homing::SeekOutcome。
void gripSeekEnd(uint8_t source,uint8_t outcome,uint8_t found);

// 位 0..2 为 M1 的位置、速度、状态更新，位 3..5 为 M2。只读已收到的回包。
struct XyCadence {
  uint32_t lastMs=0,previous[6]={};
  bool sampled=false;
  uint8_t take(uint32_t now,uint32_t started,uint32_t period,const uint32_t (&times)[6]) {
    if(sampled && now-lastMs<period) return 0;
    uint8_t mask=0;
    for(unsigned i=0;i<6;++i) {
      if(times[i]!=previous[i] && now-times[i]<=now-started) mask|=uint8_t(1U<<i);
      previous[i]=times[i];
    }
    if(mask) {lastMs=now;sampled=true;}
    return mask;
  }
};
void xySample(int32_t x,int32_t y,int16_t rpm1,int16_t rpm2,
              uint8_t flags1,uint8_t flags2,uint8_t state,uint8_t freshBits);

// 主循环和同步等待共用，单次发送预算有限。
void service();

}
