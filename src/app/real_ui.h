#pragma once
#include <Arduino.h>

// 唯一 REAL 页面：3 条记录、预览、名称/简图/累计数、变化刷新。
namespace RealUI {
using CellProvider=uint16_t(*)(uint8_t cell);
using StopHandler=void(*)();

void begin();
void serviceInput();
void service();
void refresh();
void setCellProvider(CellProvider provider);
void setStopHandler(StopHandler handler);
}

void refreshUi();
void serviceUi();
