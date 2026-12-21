#include "config.h"
#include "app/gantry.h"
#include "app/geometry.h"
#include "app/gripper.h"
#include "app/homing.h"
#include "app/lighting.h"
#include "app/pick.h"
#include "app/vision.h"
#include "app/zaxis.h"
#include "common/logger.h"
#include "drivers/camera.h"
#include "drivers/display.h"
#include "drivers/servo.h"
#include "drivers/usb.h"
#include "drivers/zdt.h"
#include "logic/console.h"
#include "logic/recovery.h"
#include "logic/startup.h"
#include "stm32h7xx_hal.h"
#include <errno.h>

namespace {
using Vision::Channel;
Channel channel=Channel::Tray;
bool probing=false;
uint32_t deadline=0;
bool commandRunning=false;
uint32_t watchIntervalValue=0;
int16_t jogTenthsValue=10;
CompetitionCommandHandler competitionCommand=nullptr;
CompetitionStatusHandler competitionStatus=nullptr;
CompetitionTravelHandler competitionTravel=nullptr;

void emitImpl(const char *fmt,...) {
  char text[192];
  va_list args;
  va_start(args,fmt);
  vsnprintf(text,sizeof(text),fmt,args);
  va_end(args);
  motionLog().println(text);
}
// 上位机反馈总开关：关闭时连实参求值一并裁掉。
// 带副作用的实参（如 moveGripperCount）必须先移入独立语句再输出。
#define emit(...) do{ if constexpr(C::hostFeedback) emitImpl(__VA_ARGS__); }while(0)
bool number(const char *p,long& v,long lo,long hi) {
  char* end=nullptr;
  errno=0;
  v=strtol(p,&end,10);
  return !errno && end!=p && !*end && v>=lo && v<=hi;
}
bool coordinate(const char*& s,int32_t& steps) {
  while(*s==' ') ++s;
  if(*s<'0' || *s>'9') return false;
  int v=0;
  while(*s>='0' && *s<='9') {
    v=v*10+(*s++-'0');
    if(v>999) return false;
  }
  v*=10;
  if(*s=='.') {
    ++s;
    if(*s<'0' || *s>'9') return false;
    v+=*s++-'0';
  }
  steps=toSteps(v);
  return true;
}
void go(const char* s) {
  int32_t x,y;
  if(!coordinate(s,x) || (*s!=' ' && *s!=',') || !coordinate(++s,y) ||
     *s || x>gantryCalibration().xMax || y>gantryCalibration().yMax) {
    emit("ERR go X Y in travel, mm with at most one decimal");return;
  }
  if(!readyForXyMove() || !moveCartesian(x,y)) {emit("ERR XY not ready");return;}
  emit("GO XY10=%d,%d",toTenths(x),toTenths(y));
}
void limits() {
  emit("GRIP base=%ld min=%ld max=%ld close_mA=%u hold_mA=%u",
       long(-gripMinPulses()),long(gripMinPulses()),long(gripMaxPulses()),gripCloseMaNow(),gripHoldMaNow());
}
void grip(const char* cmd) {
  long v=0;
  if(!strcmp(cmd,"base") || !strcmp(cmd,"base probe") ||
     (!strncmp(cmd,"base ",5) && number(cmd+5,v,1,C::gripStrokePulses-100))) {
    Homing::startGripper(Homing::Source::Manual,
                         !strcmp(cmd,"base probe"),
                         !strcmp(cmd,"base") || !strcmp(cmd,"base probe")?0:v);
    return;
  }
  if(!strncmp(cmd,"max ",4) && number(cmd+4,v,100,C::gripStrokePulses+gripMinPulses())) {
    setGripMaxPulses(v);
  } else if(!strncmp(cmd,"current ",8) && number(cmd+8,v,0,5000) && (!v || v>=50)) {
    setGripCurrentOverrideMa(v);
    Zdt::sendGripperCurrent(gripCloseMaNow());
    setGripCurrentSetMa(gripCloseMaNow());
  } else if(!strncmp(cmd,"hold ",5) && number(cmd+5,v,0,5000) && (!v || v>=50)) {
    setGripHoldOverrideMa(v);
  } else if(!strncmp(cmd,"move ",5) && number(cmd+5,v,-400,400) && v) {
    const int queued=int(moveGripperCount(v>0,abs(v)));   // 动作先行，输出随后
    emit("GRIP move queued=%d",queued);return;
  } else if(!strncmp(cmd,"goto ",5) && number(cmd+5,v,gripMinPulses(),gripMaxPulses())) {
    if(!gripBaseKnown() || !gripGoto(v)) emit("ERR grip not at target");
    return;
  } else {emit("ERR grip command or limit");return;}
  limits();
}
}

bool machineBusy() {
  return Startup::busy() || Runtime::active() || Homing::active() ||
         gantryMotion().running || gantryMotion().stopping || gripGestureRunning() ||
         gripMotionRunning() || Recovery::pending() || probing || gripBootStep();
}
void reportConfig() {
  if constexpr(C::hostFeedback) {   // 比赛版整块裁掉：不构造报文、不进 Flash
    noticef("CFG auto_home=%u auto_omega=%u XY10=%d,%d rpm=%u",C::autoHomingOnBoot,
          C::autoOmegaAfterHome,C::defaultXMaxTenths,C::defaultYMaxTenths,C::speedRpm);
    noticef("Z_US start=%d up_limit=%d open=%d edge=%d max=%d stage=%d/%d",C::servoStartUs,
          C::servoUpLimitUs,C::zPreOpenUs,C::zEdgePreOpenUs,C::zProbeMaxUs,C::stageReleaseUs,C::stagePickMaxUs);
    limits();
    noticef("XY_CHECKSUM=crc8 M1bad=%lu M2bad=%lu GRIPbad=%lu",
            (unsigned long)Zdt::axes()[0].badChecksum,(unsigned long)Zdt::axes()[1].badChecksum,
            (unsigned long)Zdt::gripper().badFrames);
    for(const auto& b:C::omegaRoutes)
      emit("BOX color=%u shape=%u XY10=%d,%d",b.color,b.shape,b.xTenths,b.yTenths);
  }
}
void printStatus() {
  if constexpr(C::hostFeedback) {   // 比赛版整块裁掉：不构造报文、不进 Flash
    emit("INIT=%s STATE=%u FAULT=%u HOME_STAGE=%u STEP=%lu MOVING=%d CAL=%d RESET=%s",Startup::name(),
         unsigned(gantryStatus()),unsigned(gantryFaultReason()),unsigned(Homing::xyStage()),(unsigned long)Homing::homeStep(),gantryMotion().running,calibrated(),Startup::resetCause());
    emit("XY10=%d,%d Z_US=%d GRIP_NET=%ld BASE_OK=%d HOLD=%d GRIP_mA=%u GRIP_FLAGS=%02X",
         toTenths(xSteps()),toTenths(ySteps()),ServoDriver::pulseUs(),long(gripperSentNet()),gripBaseKnown(),
         gripHolding(),Zdt::gripper().phaseCurrentMa,Zdt::gripper().flags);
    emit("M1=%02X/%d M2=%02X/%d (flags/rpm) UI_RX=%lu TOUCH=%lu BAD_CRC=%lu",
         Zdt::axes()[0].lastFlags,Zdt::axes()[0].speedNowRpm,Zdt::axes()[1].lastFlags,Zdt::axes()[1].speedNowRpm,
         (unsigned long)Display::rxBytes(),(unsigned long)Display::goodFrames(),(unsigned long)Display::touchBadCrc());
    int32_t x,y;
    if(Runtime::active() && competitionTravel && competitionTravel(x,y))
      emit("TARGET_XY10=%d,%d",toTenths(x),toTenths(y));
    if(competitionStatus) competitionStatus(motionLog());
  }
}

void serviceCameraProbe() {
  if(!probing) return;
  const uint8_t scene=Vision::sceneStatus(channel);
  if(!scene && !Runtime::stopped() && int32_t(millis()-deadline)<0) return;
  Vision::Target t;
  emit("CAM%u scene=%u (0 timeout, 1 object, 2 empty, 3 unstable)",channel==Channel::Tray?1:2,scene);
  if(channel==Channel::Inspection && scene) {
    // 调试：把本次 Cam2 帧里的原始目标全部列出（质量/颜色/形状不合规而被常规选择拒绝的也显示）。
    emit("CAM2 RAW reason=%u expected=%u",
         unsigned(CameraLink::catalogReason(channel)),unsigned(CameraLink::catalogExpected(channel)));
    const uint8_t count=CameraLink::receivedCount(channel);
    for(uint8_t i=0;i<count;++i) {
      Vision::Target raw;
      if(!CameraLink::at(i,raw,channel)) break;
      emit("CAM2 TARGET u10=%u v10=%u shape=%u color=%u quality=%u",
           raw.x10,raw.y10,unsigned(raw.shape),unsigned(raw.color),unsigned(raw.quality));
    }
  }
  if(scene==1 && Vision::selected(t,channel)) {
    emit("PIXEL10=%u,%u shape=%u color=%u quality=%u",t.x10,t.y10,t.shape,t.color,t.quality);
    float x,y;
    if(channel==Channel::Tray && VisionGeometry::estimate(t,x,y)) {
      const bool inside=VisionGeometry::clampToTravel(x,y,C::defaultXMaxTenths/10.f,C::defaultYMaxTenths/10.f);
      emit("CAM XY10=%ld,%ld inside=%d",lroundf(x*10),lroundf(y*10),inside);
    }
  }
  Vision::complete(1,channel);
  probing=false;
  Lighting::endVisionLighting();
}

static void runCommand(const char* s) {
  long v=0;
  if(!strcmp(s,"help")) {
    emit("home | omega [once/status/clear] | stop | recover | status | params | log | watch [200..10000/off]");
    emit("go X Y | step 0.1/1/5 | x+ x- y+ y- | z up/US | grip base [probe/pulses] | grip limits/max N/goto N/move N/current mA/hold mA");
    emit("camera request(Cam1)/inspect(Cam2)/status | xy current mA | brightness 0..255 | dfu | reboot");return;
  }
  if(!strcmp(s,"status")) return printStatus();
  if(!strcmp(s,"params")) return reportConfig();
  if(!strcmp(s,"log")) {printNoticeLog();return;}
  if(!strcmp(s,"grip limits")) return limits();
  if(!strcmp(s,"omega status")) {
    if(competitionStatus) competitionStatus(motionLog());
    return;
  }
  if(!strcmp(s,"camera status")) {
    if constexpr(C::hostFeedback) CameraLink::printStatus(motionLog());
    return;
  }
  if(!strcmp(s,"watch off")) watchIntervalValue=0;
  else if(!strcmp(s,"watch")) watchIntervalValue=1000;
  else if(!strncmp(s,"watch ",6) && number(s+6,v,200,10000)) watchIntervalValue=v;
  else if(!strcmp(s,"reboot")) {
    // 只软复位 MCU：三台驱动器不断电；USB CDC 会断开再回来
    emit("REBOOTING");
    if constexpr(C::hostFeedback) Serial.flush();   // 比赛版无输出，跳过发送等待
    delay(50);
    NVIC_SystemReset();
  }
  else if(machineBusy()) emit("ERR busy; status or stop");
  else if(!strcmp(s,"home")) Startup::home();
  else if(!strcmp(s,"recover")) Recovery::request();
  else if(!strcmp(s,"z up")) {const int up=int(raiseServo());emit("Z_UP=%d",up);}   // 动作先行
  // 相机单次探测不发运动指令：Omega 未开或 STOP 锁存时也可用，只要求机器不在运动中。
  else if(!strcmp(s,"camera request") || !strcmp(s,"camera inspect")) {
    channel=!strcmp(s,"camera request")?Channel::Tray:Channel::Inspection;
    if(channel==Channel::Tray) Lighting::trayLight();else Lighting::setCam2Light(true);
    probing=true;deadline=millis()+8000;
    Vision::requestFresh(channel);
    emit("CAM probe; no motion");
  }
  else if(Runtime::stopped()) emit("ERR stopped; inspect then home");
  else if(!strcmp(s,"omega clear")) {
    if(competitionCommand) competitionCommand(s);
  }
  else if(!strcmp(s,"omega") || !strcmp(s,"omega once")) {
    if(Startup::ready()) {
      if(competitionCommand) competitionCommand(s);
    }
    else emit("ERR initialize with home first");
  }
  else if(!strncmp(s,"xy current ",11) && number(s+11,v,0,5000) && (!v || v>=50) && stationary()) {
    const uint16_t ma=v?v:C::normalCurrentMa;
    if(applyClosedLoopCurrent(ma,400)) {gantrySetXyCurrentOverride(v);emit("XY_mA=%u",ma);}
    else emit("ERR xy current not acknowledged");
  }
  else if(!strncmp(s,"brightness ",11) && number(s+11,v,0,255)) {
    Lighting::setBrightness(v);emit("BRIGHTNESS=%ld",v);
  }
  else if(!strncmp(s,"go ",3)) go(s+3);
  else if(!strcmp(s,"step 0.1") || !strcmp(s,"step 1") || !strcmp(s,"step 5")) {
    jogTenthsValue=s[5]=='0'?1:(s[5]-'0')*10;emit("STEP10=%d",jogTenthsValue);
  }
  else if((s[0]=='x' || s[0]=='y') && (s[1]=='+' || s[1]=='-') && !s[2]) {
    if(readyForXyMove()) jog(s[0]=='y',s[1]=='+'?1:-1,jogTenthsValue);else emit("ERR XY not ready");
  }
  else if(!strncmp(s,"z ",2) && number(s+2,v,-32768,32767) && stationary()) {
    const int16_t us=ServoDriver::writeAndRead(v);emit("Z_US=%d",int(us));
  }
  else if(!strncmp(s,"grip ",5) && stationary() && ServoDriver::pulseUs()<=C::servoUpLimitUs) grip(s+5);
  else emit("ERR command, range or state; type help");
  if(!strncmp(s,"watch",5)) emit("WATCH_MS=%lu",(unsigned long)watchIntervalValue);
}

uint32_t watchInterval() {return watchIntervalValue;}

void setCompetitionHandlers(CompetitionCommandHandler command,
                            CompetitionStatusHandler status,
                            CompetitionTravelHandler travel) {
  competitionCommand=command;
  competitionStatus=status;
  competitionTravel=travel;
}

void usbCommand(const char* s) {
  if(!strcmp(s,"stop") || !strcmp(s,"omega stop") || !strcmp(s,"grip stop")) {
    Startup::stop();
    return;
  }
  if(commandRunning) {motionLog().println("ERR busy");return;}
  commandRunning=true;
  if(!strcmp(s,"dfu")) {
    if(!machineBusy() && !gripHolding() && ServoDriver::pulseUs()<=C::servoUpLimitUs) {
      Lighting::endVisionLighting();
      Usb::enterRomDfu();
    } else motionLog().println("ERR DFU requires idle machine");
  } else runCommand(s);
  commandRunning=false;
}
