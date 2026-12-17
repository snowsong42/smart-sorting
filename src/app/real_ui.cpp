#include "app/real_ui.h"
#include "drivers/display.h"

namespace {
// 每行四个图标控件，依次为序号、名称、简图、累计数。
constexpr uint16_t realFirstAddr=0x0140;
constexpr uint8_t realCellCount=12;
uint16_t lastReal[realCellCount];
uint8_t realCursor=0;
uint32_t nextUiMs=0;
RealUI::CellProvider cellProvider=nullptr;
RealUI::StopHandler stopHandler=nullptr;

void sendRealChange() {
  for(uint8_t n=0;n<realCellCount;++n) {
    const uint8_t cell=realCursor;
    realCursor=(realCursor+1)%realCellCount;
    const uint16_t value=cellProvider?cellProvider(cell):0;
    if(lastReal[cell]==value) continue;
    Display::writeWord(realFirstAddr+cell,value);
    lastReal[cell]=value;
    nextUiMs=millis()+20;
    return;
  }
  nextUiMs=millis()+20;
}
}

namespace RealUI {
void begin() {
  for(uint16_t &value:lastReal) value=0xFFFF;
  nextUiMs=millis();
}

void refresh() {nextUiMs=millis();}

void serviceInput() {
  uint16_t key=0;
  while(Display::readKey(key)) {
    if(key==Display::stopKey && stopHandler) stopHandler();
  }
}

void service() {
  serviceInput();
  if(int32_t(millis()-nextUiMs)<0 || !Display::writable()) return;
  static uint32_t resendAt=0;
  if(int32_t(millis()-resendAt)>=0) {
    for(uint16_t &value:lastReal) value=0xFFFF;
    resendAt=millis()+3000;
  }
  sendRealChange();
}

void setCellProvider(CellProvider provider) {cellProvider=provider;}
void setStopHandler(StopHandler handler) {stopHandler=handler;}
}

void refreshUi() {RealUI::refresh();}
void serviceUi() {RealUI::service();}
