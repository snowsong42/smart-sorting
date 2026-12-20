#pragma once
#include "drivers/camera.h"

// Cam1 棋盘格平面单应映射，原图坐标（0.1 像素）→ 未限幅的托盘 X/Y（mm）。
namespace VisionGeometry {
bool estimate(const CameraLink::Target& target,float& xRedMm,float& yRedMm);
bool clampToTravel(float& x,float& y,float xMax,float yMax);
}
