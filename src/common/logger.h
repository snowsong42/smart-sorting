#pragma once
#include <Arduino.h>

constexpr uint8_t noticeLines=32,noticeWidth=96;

// 日志输出由上层注入（USB CDC），本层不直接依赖驱动或顶层。
void setLoggerOutput(Print* output);
Print& motionLog();
void notice(const char* text);
void noticef(const char* format,...);
void printNoticeLog();
