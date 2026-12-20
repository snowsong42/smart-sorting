#pragma once
#include <Arduino.h>
#include "config.h"

constexpr uint8_t noticeLines=32,noticeWidth=96;

// 日志输出由上层注入（USB CDC），本层不直接依赖驱动或顶层。
void setLoggerOutput(Print* output);
Print& motionLogOutput();   // 调试版真实输出（BoundedCdc）
void noticeImpl(const char* text);
void noticefImpl(const char* format,...);
void printNoticeLogImpl();

// 诊断整行提交。返回 false 时调用方保留记录，下一轮再试。
constexpr size_t diagnosticLineSize=128;
bool diagnosticOutputReady();
bool tryDiagnosticLine(const char* line,size_t length);

// 比赛版空输出：print/println 为模板空方法（按名隐藏基类重载），
// 编译器可整体消除调用与数字格式化；write 不向任何端口写字节。
struct NullPrint : Print {
  size_t write(uint8_t) override {return 1;}
  size_t write(const uint8_t*,size_t len) override {return len;}
  template<class T,class... U> void print(T,U...) const {}
  template<class... T> void println(T...) const {}
  void println() const {}
};

inline NullPrint nullLog;

// 静态类型随开关切换：false 时为 NullPrint&（调用点整体消除），
// true 时为 Print&（现有 BoundedCdc）。丢弃分支不参与 auto 推导。
inline auto& motionLog() {
  if constexpr(C::hostFeedback) return motionLogOutput();
  else return nullLog;
}

// 上位机反馈总开关：关闭时连实参求值一并裁掉（if constexpr 的
// 丢弃分支不生成代码），避免在各业务文件里散布判断。
#define notice(text) do{ if constexpr(C::hostFeedback) noticeImpl(text); }while(0)
#define noticef(...) do{ if constexpr(C::hostFeedback) noticefImpl(__VA_ARGS__); }while(0)
#define printNoticeLog() do{ if constexpr(C::hostFeedback) printNoticeLogImpl(); }while(0)
