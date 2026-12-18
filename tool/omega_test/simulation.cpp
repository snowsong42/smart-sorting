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
  for(int i=0;i<12;i++){
    const int row=i<3?i:2;
    Competition::previewRoute(i%6+1);
    assert(Competition::realCell(row*4)==i+1);
    assert(Competition::realCell(row*4+1)==i%6+1 && Competition::realCell(row*4+2)==i%6+1);
    assert(!Competition::realCell(row*4+3));
    Competition::recordPlacement();
    for(int j=0;j<=row;j++){
      int item=i-row+j;
      assert(Competition::realCell(j*4)==item+1);
      assert(Competition::realCell(j*4+1)==item%6+1);
      assert(Competition::realCell(j*4+2)==item%6+1);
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
