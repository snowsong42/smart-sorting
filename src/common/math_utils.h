#pragma once
#include <stdint.h>

inline int32_t abs32(int32_t v) {return v<0?-v:v;}

// 有符号 64 位除法四舍五入。
inline int32_t roundDiv(int64_t n,int32_t d) {
  return int32_t(n<0?-((-n+d/2)/d):(n+d/2)/d);
}

template<typename T>
inline T clampValue(T value,T low,T high) {
  return value<low?low:(value>high?high:value);
}

// 32 位时间戳差值（处理 millis() 回绕）。
inline uint32_t timeSince(uint32_t now,uint32_t then) {return now-then;}
inline int32_t timeUntil(uint32_t now,uint32_t deadline) {return int32_t(deadline-now);}

// 按比例换算并四舍五入（单位换算统一入口）。
inline int32_t scaleRound(int64_t value,int32_t numerator,int32_t denominator) {
  return roundDiv(value*numerator,denominator);
}
