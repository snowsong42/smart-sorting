#pragma once
#include "drivers/camera.h"

// 当前五点标定：像素 u/v（0.1 像素）→ 托盘平面 X/Y（mm）。
namespace VisionGeometry {
bool estimate(const CameraLink::Target& target,float& xRedMm,float& yRedMm);
bool clampToTravel(float& x,float& y,float xMax,float yMax);
}
