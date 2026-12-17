#include "drivers/usb.h"
#include "common/board.h"
#include "common/logger.h"
#include "config.h"
#include "stm32h7xx_hal.h"
#include <ctype.h>
#include <string.h>

namespace {
// DevEBox STM32H743VIT6 ROM 启动入口。
constexpr uint32_t kRomVectorTable=0x1FF09800UL;
Usb::LineHandler lineHandler=nullptr;
}

namespace Usb {
void setLineHandler(LineHandler handler) {lineHandler=handler;}

void enterRomDfu() {
  Serial.println("ENTERING_DFU");
  Serial.flush();
  delay(100);
  Serial.end();
  delay(100);
  __disable_irq();
  RCC->AHB1ENR &= ~RCC_AHB1ENR_USB2OTGFSEN;
  __DSB();
  if (SCB->CCR & SCB_CCR_DC_Msk) SCB_DisableDCache();
  if (SCB->CCR & SCB_CCR_IC_Msk) SCB_DisableICache();
  MPU->CTRL = 0;
  __DSB();
  __ISB();
  HAL_DeInit();
  HAL_RCC_DeInit();
  SysTick->CTRL = SysTick->LOAD = SysTick->VAL = 0;
  for (uint32_t i = 0; i < sizeof(NVIC->ICER) / sizeof(NVIC->ICER[0]); ++i) {
    NVIC->ICER[i] = 0xFFFFFFFFUL;
    NVIC->ICPR[i] = 0xFFFFFFFFUL;
  }
  SCB->VTOR = kRomVectorTable;
  __set_CONTROL(0);
  __set_MSP(*reinterpret_cast<volatile uint32_t *>(kRomVectorTable));
  __enable_irq();
  auto boot = reinterpret_cast<void (*)()>(
      *reinterpret_cast<volatile uint32_t *>(kRomVectorTable + 4U));
  boot();
  while (true) {}
}

void begin() {
  pinMode(Board::usbLed,OUTPUT);
  digitalWrite(Board::usbLed,HIGH);
  Serial.begin(C::baud);
  setLoggerOutput(&Serial);
}

void service() {
  static uint32_t last=0;
  static char buf[80];
  static size_t n=0;
  static bool overflow=false;
  if(millis()-last>=750) {last=millis();digitalWrite(Board::usbLed,!digitalRead(Board::usbLed));}
  for(unsigned i=0;i<96 && Serial.available();++i) {
    const int ch=Serial.read();
    if(ch<0) return;
    if(ch=='\r' || ch=='\n') {
      if(overflow) {overflow=false;n=0;motionLog().println("ERR line too long");continue;}
      while(n && buf[n-1]==' ') --n;
      if(!n) continue;
      char line[sizeof buf];
      memcpy(line,buf,n);
      line[n]=0;
      n=0;
      motionLog().println();
      if(lineHandler) lineHandler(line);
      motionLog().print("> ");
      return;
    }
    if(overflow) continue;
    if(ch==8 || ch==127) {
      if(n) {--n;motionLog().print("\b \b");}
    } else if(ch>=32 && ch<=126 && (n || ch!=' ')) {
      if(n>=sizeof(buf)-1) {overflow=true;continue;}
      buf[n++]=char(tolower(ch));
      motionLog().write(uint8_t(ch));
    }
  }
}
}
