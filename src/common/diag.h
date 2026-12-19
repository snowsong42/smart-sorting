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

// XY 运动快照（主循环从 RAM 现值取，不新增驱动器查询）。
void xySample(int32_t x,int32_t y,int16_t rpm1,int16_t rpm2,
              uint8_t flags1,uint8_t flags2,uint8_t state);

// 主循环分批发送：每次有限行数，避免长文本阻塞。
void service();

}