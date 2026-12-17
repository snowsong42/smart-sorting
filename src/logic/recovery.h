#pragma once
#include <Arduino.h>

// 顶层恢复策略：电机清障、堵转/丢反馈/基准丢失/释放未确认等统一在这里决策。
namespace Recovery {
enum class Action : uint8_t { Retry, Rescan, RehomeGripper, Resume, Abort };
constexpr uint8_t kRecoverLimit=4;

bool request();
void cancel();
bool pending();
uint32_t startedAtMs();
void service();
Action plan(bool holding,uint8_t recoverStreak);
}
