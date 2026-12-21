// 上位机反馈总开关双模式回放测试。verify.py 以 hostFeedback=false/true
// 各编译运行一次（sed 临时切换 config.h 后还原）。
// 比赛版断言：业务 TX=0、命令照常派发、动作照常执行（含 grip move / z up）。
// 调试版断言：输出可解析（提示符、notice 时间戳格式）、Diag 行与丢弃
// 计数可见、可写空间为零时 notice 不挂死、STOP 持续被服务。
// 两版共用同一输入，动作计数必须一致。
#define HOST_FEEDBACK_REAL_CONSOLE
#include "mock.hpp"
#include "common/logger.cpp"
#include "drivers/usb.cpp"
#include "logic/console.cpp"

#include <cstdio>

// console.cpp/usb.cpp 特有依赖的 mock（simulation 不编译这两个文件，
// mock.hpp 不提供）。计数器供两版动作一致性断言。
int moveGripperCountCalls=0,raiseServoCalls=0,applyCurrentCalls=0;
bool moveGripperCount(bool,uint16_t count) {++moveGripperCountCalls;return true;}
bool raiseServo() {++raiseServoCalls;return true;}
bool applyClosedLoopCurrent(uint16_t,uint32_t) {++applyCurrentCalls;return true;}
namespace ServoDriver {
int16_t pulseUs() {return 1200;}
int16_t writeAndRead(int16_t v) {return v;}
}
namespace Vision {
void requestFresh(Channel) {}
uint8_t sceneStatus(Channel) {return 0;}
bool selected(Target&,Channel) {return false;}
bool complete(uint8_t,Channel) {return false;}
}
namespace CameraLink {
void printStatus(Print&) {}
uint8_t catalogReason(Channel) {return 0;}
uint8_t catalogExpected(Channel) {return 0;}
uint8_t receivedCount(Channel) {return 0;}
bool at(uint8_t,Target&,Channel) {return false;}
}
// console.cpp 还引用的其余符号（geometry 真实实现也行，这里 mock 更轻）。
uint16_t gripCloseMaNow() {return C::gripCloseCurrentMa;}
uint16_t gripHoldMaNow() {return C::gripHoldCurrentMa;}
void jog(int8_t,int8_t,int16_t) {}
void Zdt::sendGripperCurrent(uint16_t) {}
namespace Competition {void stop() {}}
namespace VisionGeometry {
bool estimate(const CameraLink::Target&,float& x,float& y) {x=0;y=0;return true;}
bool clampToTravel(float&,float&,float,float) {return true;}
}

void pump() {   // 排空注入的输入（行完成后 service 会提前返回，循环继续）
  while(Serial.available()) Usb::service();
}

size_t occurrences(const std::string& token) {
  size_t n=0,pos=0;
  while((pos=Serial.tx.find(token,pos))!=std::string::npos) {++n;pos+=token.size();}
  return n;
}

int main() {
  Usb::setLineHandler(usbCommand);
  Usb::begin();   // 调试版在此把 motionLog 接到 TestSerial

  // 回放序列：启动后状态查询、watch、退格修正、错误命令、home、
  // grip move、z up、reboot（NVIC_SystemReset 为空 stub，不复位）、stop。
  Serial.rx="status\nparams\nlog\nwatch 500\nsto\x7fop\nbogus\nhome\n"
            "grip move 100\nz up\nreboot\nstop\n";
  pump();

  // ---- 比赛版：业务 TX 必须为零 ----
  if constexpr(!C::hostFeedback) {
    assert(Serial.tx.empty());
    // 显式走一遍 Impl 层，确认底层缓存也不写任何字节
    noticeImpl("contest probe");
    noticefImpl("contest probe %d",1);
    Diag::gripSample(1,7,3,-2,0,268,7);
    Diag::gripSeekEnd(1,2,1);
    Diag::xySample(1500,50,10,-10,3,3,2,63);
    Diag::service();
    assert(Serial.tx.empty());
  }

  // ---- 调试版：输出可解析 ----
  if constexpr(C::hostFeedback) {
    assert(!Serial.tx.empty());
    assert(Serial.tx.find("> ")!=std::string::npos);      // 提示符
    assert(Serial.tx.find("sto\b \bop\r\n")!=std::string::npos);
    // notice 时间戳格式
    noticeImpl("debug probe");
    noticefImpl("debug probe %d",7);
    assert(Serial.tx.find("ms] debug probe 7")!=std::string::npos);
    // 单行截断显式标记（尾部 XYZW 被裁掉，第 92 字符起替换为 ...）
    noticefImpl("%s","TRUNC12345678901234567890123456789012345678901234567890"
                      "1234567890123456789012345678901234567890123456789XYZW");
    assert(Serial.tx.find("01234567890123456789") !=std::string::npos);  // 未截断部分保留
    assert(Serial.tx.find("XYZW")==std::string::npos);                   // 超出部分被裁
    assert(Serial.tx.find("012345678901234567...")!=std::string::npos);  // 截断点有显式 ...
    // log 回放语义保留
    Serial.rx="log\n";Serial.rxPos=0;pump();
    assert(Serial.tx.find("LOG lines=")!=std::string::npos);
  }

  // ---- 两版动作一致性（验收 3 的核心：对比同一输入下动作调用次数）----
  assert(moveGripperCountCalls==1);   // grip move 100 执行了
  assert(raiseServoCalls==1);         // z up 执行了（动作已拆出 emit 实参）
  assert(startupHomeCalls==1);        // home 派发了
  assert(startupStopCalls==2);        // 退格修正的 stop + 末尾 stop
  assert(applyCurrentCalls==0);       // 未发 xy current

  // ---- 调试版：Diag 行可解析 + 环形覆盖丢弃计数 ----
  if constexpr(C::hostFeedback) {
    Diag::XyCadence cadence;
    uint32_t timestamps[6]={};
    assert(!cadence.take(0,0,100,timestamps));
    timestamps[0]=1;
    assert(!cadence.take(3,2,100,timestamps));
    timestamps[0]=4;
    assert(cadence.take(4,2,100,timestamps)==1);
    timestamps[4]=80;
    assert(!cadence.take(103,2,100,timestamps));
    assert(cadence.take(104,2,100,timestamps)==16);
    assert(!cadence.take(204,2,100,timestamps));

    Serial.tx.clear();
    Diag::gripSample(1,0x07,0x03,-2,0,268,7);
    Diag::gripSeekEnd(1,2,1);
    Diag::xySample(1500,50,10,-10,3,3,2,63);
    Diag::service();
    assert(Serial.tx.find("GS t=")!=std::string::npos);
    assert(Serial.tx.find("GS! src=1 outcome=2 found=1")!=std::string::npos);
    assert(Serial.tx.find("XY t=")!=std::string::npos);
    assert(Serial.tx.find(" seq=1\r\nGS! ")!=std::string::npos);
    assert(Serial.tx.find(" seq=2\r\nXY ")!=std::string::npos);
    assert(Serial.tx.find(" fr=63 seq=3\r\n")!=std::string::npos);

    // 两个队列同时装满，分批排空，不应产生丢弃。
    Serial.tx.clear();
    for(int i=0;i<32;++i) {
      Diag::gripSample(1,7,3,i,0,268,7);
      Diag::xySample(i,50,10,-10,3,3,2,1);
    }
    Diag::service();
    assert(occurrences("\r\n")==4);
    for(int i=0;i<15;++i) Diag::service();
    assert(occurrences("GS t=")==32 && occurrences("XY t=")==32);
    assert(!occurrences("GD drop="));

    Serial.tx.clear();
    Serial.writable=0;
    for(int i=0;i<33;++i) {Diag::gripSample(1,7,3,i,0,268,7);Diag::service();}
    Serial.writable=4;
    Diag::service();
    assert(Serial.tx.empty());
    Serial.writable=127;
    Serial.maxWrite=0;
    delay(C::diagRetryMs);
    Diag::service();
    assert(Serial.tx.empty());
    Serial.maxWrite=127;
    Diag::service();
    assert(Serial.tx.empty());
    delay(C::diagRetryMs);
    for(int i=0;i<9;++i) Diag::service();
    assert(occurrences("GD drop=1\r\n")==1 && occurrences("GS t=")==32);
    assert(!occurrences(" raw=0 ") && occurrences(" raw=32 ")==1);
    assert(!occurrences(" seq=68\r\n") && occurrences(" seq=100\r\n")==1);

    // 剩余空间不足时不写半行，实际短写时先续完尾部。
    Serial.tx.clear();
    Serial.writable=8;
    Diag::gripSeekEnd(2,3,0);
    Diag::service();
    assert(Serial.tx.empty());
    Serial.writable=127;
    Serial.maxWrite=5;
    delay(C::diagRetryMs);
    const uint32_t recordedMs=tick-C::diagRetryMs;
    Diag::service();
    assert(Serial.tx=="GS! s");
    Serial.maxWrite=127;
    Diag::service();
    assert(Serial.tx=="GS! src=2 outcome=3 found=0 t="+std::to_string(recordedMs)+" seq=101\r\n");
    Serial.tx.clear();
    motionLog().print("> ");
    Diag::xySample(1,2,3,4,5,6,7,8);
    Diag::service();
    assert(Serial.tx.find("> \r\nXY t=")==0);
    assert(occurrences(" seq=102\r\n")==1);

    // 拥塞：可写空间长期为零。BoundedCdc 2ms 超时丢弃，不挂死、不阻塞 STOP。
    Serial.writable=0;
    const uint32_t callsBefore=microsCalls;
    noticeImpl("congestion probe");
    assert(microsCalls-callsBefore<20);   // 未忙等（few poll iterations）
    // STOP 在拥塞期间仍被服务（接收路径与输出无关）
    Serial.rx="stop\n";Serial.rxPos=0;pump();
    assert(startupStopCalls==3);
    Serial.writable=64;   // 拥塞恢复
    noticeImpl("recovered probe");
    assert(Serial.tx.find("ms] recovered probe")!=std::string::npos);
  }

  // ---- 比赛版：STOP 在零可写空间同样被服务 ----
  if constexpr(!C::hostFeedback) {
    Serial.writable=0;
    Serial.rx="stop\n";Serial.rxPos=0;pump();
    assert(startupStopCalls==3);
    Serial.writable=64;
  }

  std::puts(C::hostFeedback?"PASS host feedback debug build replay"
                           :"PASS host feedback contest build replay (business TX=0)");
  return 0;
}
