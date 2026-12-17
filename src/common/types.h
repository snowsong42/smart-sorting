#pragma once
#include <stdint.h>

// 形状与颜色编号与相机协议、储物盒表一致；0 表示未知。
enum class Shape : uint8_t { Unknown=0, Cuboid=1, Cylinder=2, Prism=3 };
enum class Color : uint8_t { Unknown=0, Red=1, Blue=2 };

// 相机给出的一块物料（像素/毫米换算由 geometry 完成）。
struct Object {
  Shape shape=Shape::Unknown;
  Color color=Color::Unknown;
  uint8_t quality=0;
};

// 0.1 mm 单位的平面坐标。
struct Position { int16_t x10=0, y10=0; };

// 动作结果统一用明确枚举，禁止静默失败。
enum class ActionResult : uint8_t {
  Running, Success, Timeout, FeedbackLost, Stall, NotReady,
  PositionMismatch, ReleaseUnconfirmed, Cancelled, Failed
};

enum Status : uint8_t {Unhomed=0,Partial=1,Ready=2,Moving=3,Stopped=4,Error=5};

enum FaultReason : uint8_t {NoFault=0,StallM1=1,StallM2=2,LostFeedback=3,
                            MoveTimeout=4,CommandRejected=5,StopTimeout=6,
                            HomeTimeout=7,HomeRejected=8};
