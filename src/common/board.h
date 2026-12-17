#pragma once
#include <Arduino.h>

// 板级引脚定义。特殊复用（PA9_ALT1/PA10_ALT1 选 USART1）必须保留。
namespace Board {
// 三路张大头 UART：构造参数为 (RX, TX)。
constexpr pin_size_t motor1Rx=PD6, motor1Tx=PD5;
constexpr pin_size_t motor2Rx=PD9, motor2Tx=PD8;
constexpr pin_size_t gripperRx=PD0, gripperTx=PD1;
// 触摸屏 UART：PA9/PA10 选择 USART1 复用。
constexpr pin_size_t screenRx=PA10_ALT1, screenTx=PA9_ALT1;

// Z 轴舵机 PWM 与三路压到位探针。
constexpr pin_size_t servoPwm=PD14;
constexpr pin_size_t touchPins[3]={PC0,PC1,PC4};

// 灯带 WS2812 与 USB 活动灯。
constexpr pin_size_t ledStrip=PE9;
constexpr pin_size_t usbLed=PA1;

// 两路相机 I²C 从机。
constexpr pin_size_t camera1Scl=PB8, camera1Sda=PB9;
constexpr pin_size_t camera2Scl=PB10, camera2Sda=PB11;
}
