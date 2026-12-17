#pragma once
#include <Arduino.h>

// USB CDC：行缓冲、回显、命令上交与 ROM DFU 跳转。
namespace Usb {
using LineHandler=void(*)(const char* line);
void begin();
void service();
void setLineHandler(LineHandler handler);
void enterRomDfu();
}
