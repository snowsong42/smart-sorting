// Same Omega, Z, pick sequence and camera frame parser as the firmware.
#include "mock.hpp"
#include "drivers/servo.cpp"
#include "drivers/camera.cpp"
#include "app/vision.cpp"
#include "app/geometry.cpp"
#include "app/zaxis.cpp"
#include "app/pick.cpp"
#include "main.cpp"

int main(int argc,char **argv){
  std::string scenario=argv[1];
  failOpen=scenario=="release" || scenario=="release_rebase";
  recoverOpen=scenario=="release_rebase";
  interruptDrop=scenario=="stop";
  staleRelease=scenario=="stale" || scenario=="late";
  if(scenario=="late") staleUntil=1;
  stopRecheck=scenario=="stop_recheck";
  overshootPick=scenario=="reopen";
  if(scenario=="overshoot" || staleRelease || stopRecheck) overshoot=68;
  if(scenario=="excess") overshoot=101;
  // groupFor 边界：形状 1..9 × 颜色 1..6 = 1..54，非法返回 0。
  assert(CameraLink::groupFor(4,3)==21 && CameraLink::groupFor(9,6)==54);
  assert(CameraLink::groupFor(0,1)==0 && CameraLink::groupFor(1,0)==0 && CameraLink::groupFor(10,6)==0);
  for(int i=0;i<12;i++){
    const int row=i<3?i:2;
    const int type=7+(i*4)%48;  // 7..54，与盒号 1..6 永不相同，验证 UI 显示类型而非盒号
    Competition::previewRoute(i%6+1,type);
    assert(Competition::realCell(row*4)==i+1);
    assert(Competition::realCell(row*4+1)==type && Competition::realCell(row*4+2)==type);
    assert(!Competition::realCell(row*4+3));
    Competition::recordPlacement();
    for(int j=0;j<=row;j++){
      int item=i-row+j;
      int itemType=7+(item*4)%48;
      assert(Competition::realCell(j*4)==item+1);
      assert(Competition::realCell(j*4+1)==itemType);
      assert(Competition::realCell(j*4+2)==itemType);
      assert(Competition::realCell(j*4+3)==item+1);
    }
  }
  Competition::clearBatch();
  for(int i=0;i<12;i++) assert(!Competition::realCell(i));
  CameraLink::begin();
  Vision::begin();
  Competition::begin();
  Competition::command(scenario=="batch"?"omega":"omega once");
  std::string line;
  while(std::getline(std::cin,line)){
    if(line.size()>2){
      auto &bus=CameraLink::links[line[0]-'1'];
      assert(line.size()-2<=32);
      bus.rxLength=line.size()-2;
      for(int i=0;i<bus.rxLength;i++) bus.rx[i]=line[i+2];
      bus.pending=true;
    }
    tick+=50;
    CameraLink::service();Competition::service();
    for(auto &bus:CameraLink::links){
      for(int i=0;i<32 && bus.reply[i];++i) std::cout<<char(bus.reply[i]);
      std::cout<<'|';
    }
    std::cout<<int(Competition::phaseNumber())<<' '<<Competition::placedCount()<<' '<<grabs<<' '
             <<drops<<' '<<homes<<' '<<pushes<<' '<<box<<' '<<x<<' '<<y<<' '
             <<int(mockStageOccupied)<<' '<<Competition::failureReason()<<std::endl;
  }
}
