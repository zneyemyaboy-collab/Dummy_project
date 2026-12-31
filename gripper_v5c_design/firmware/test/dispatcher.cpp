// Compiled on the PC with the exact patched REF receive function, Fibre handler and HAL TX gate.
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include "instances/bcan_ref.hpp"
#define DUMMY_DIRECTED_IDLE_CAN 1
#define DUMMY_STANDBY_POWER 1
#define DUMMY_RGB_RING 1
enum {DISABLE=0,CAN1=1,CAN2=2,CAN_ID_STD=0,CAN_RTR_DATA=0,HAL_CAN_ERROR_BOF=4,HAL_CAN_ERROR_EPV=8,HAL_ERROR=-1};
uint32_t tickCount=0;uint32_t HAL_GetTick(){return tickCount;}
int mask=0;uint32_t __get_PRIMASK(){return mask;}
void __disable_irq(){mask=1;} void __set_PRIMASK(uint32_t i){mask=int(i);}
struct CAN_TxHeaderTypeDef {uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime;};
using CAN_RxHeaderTypeDef=CAN_TxHeaderTypeDef;
struct Handle{int Instance;};struct CAN_context{Handle*handle;};
Handle hcan1{CAN1},hcan2{CAN2};uint32_t HAL_CAN_GetError(Handle*){return 0;}
namespace idle_can{
 constexpr unsigned kJoints=6;
 struct Axis{unsigned n=0;void onReply(){++n;}};
 struct{unsigned invalidRx=0;Axis axis[6];}diag;
}
struct StandbyPower{enum Status{Awake,Asleep};Status current=Awake;Status status(){return current;}};
struct Joint{int temperature=0;int angle=0;void UpdateAngleCallback(float f,int){angle=int(f);}};
struct DummyRobot{
 StandbyPower standbyPower{};Joint* motorJ[7]{};unsigned updates=0;
 void UpdateJointAnglesCallback(){++updates;}
 size_t BCanExchange(const uint8_t*,size_t,uint8_t*,size_t);
};
DummyRobot dummy;
bcan::Frame sent;
namespace bc_ref{
 bool send(const bcan::Frame& f){assert(!mask&&bcan::permitted(f.id,false,false,f.dlc,f.d,false));sent=f;return true;}
}
#include "bcan_ref.cpp"
#include "can_protocol.cpp"
int tx_guard(Handle*hcan,CAN_TxHeaderTypeDef*pHeader,uint8_t *aData){
#include "tx_gate.inc"
 return 0;
}
#define main other_main
#include "control_test.cpp"
#undef main
void fiber(uint8_t op,uint8_t* out,uint16_t token=0,uint16_t gap=0){
 uint8_t bytes[8]={bcan::Wire,op};
 bcan::put(bytes+2,token);bcan::put(bytes+4,gap);bytes[7]=bcan::check8(bytes,7);
 assert(dummy.BCanExchange(op?bytes:nullptr,op?8:0,out,30)==30);
 assert(!mask&&out[0]==bcan::Wire&&out[29]==bcan::check8(out,29));
}
int main(){
 assert(txHeader.DLC==8);
 CAN_context ctx{&hcan1};CAN_RxHeaderTypeDef h{};uint8_t d[8]={},out[30]={};
 Joint j[7];for(unsigned i=0;i<7;i++)dummy.motorJ[i]=j+i;
 for(unsigned id=0;id<2048;id++){
  unsigned before=dummy.updates;h.StdId=id;h.DLC=8;
  OnCanMessage(&ctx,&h,d);
  const bool isJoint=id>>7>=1&&id>>7<=6;
  bool reply=isJoint&&((id&0x7f)==0x23||(id&0x7f)==0x25);
  assert(dummy.updates==before+reply);
  assert((tx_guard(&hcan1,&h,d)==0)==(isJoint&&(id&127)==0x23));
  assert(tx_guard(&hcan2,&h,d)!=0);
  h.DLC=2;auto prior=dummy.updates;OnCanMessage(&ctx,&h,d);assert(prior==dummy.updates);
 }
 for(int op=0;op<=255;op++){
  h.StdId=bcan::Node;h.DLC=2;d[0]=uint8_t(op);d[1]=bcan::sum(h.StdId,d,1);
  assert((tx_guard(&hcan1,&h,d)==0)==bcan::permitted(h.StdId,false,false,h.DLC,d,false));
 }
 for(auto r:{bcan::enable(false),bcan::enable(true),bcan::relative(10,5,2),bcan::stop()}){
  h.StdId=bcan::Node;h.DLC=r.dlc;assert(tx_guard(&hcan1,&h,r.d)!=0);
 }
 auto old=dummy.updates;
 for(unsigned idx:{0u,0x3a3u,0x3a5u,0x381u,0x382u,0x383u,0x3e0u,0x3e1u,0x3f1u,0x7ffu,0x800u}){
  h.StdId=idx;h.DLC=8;OnCanMessage(&ctx,&h,d);assert(old==dummy.updates);
 }
 h.StdId=0x323;h.DLC=5;float pos=12.25f;std::memcpy(d,&pos,4);
 OnCanMessage(&ctx,&h,d);assert(j[6].angle==12);old=dummy.updates;
 h.IDE=4;OnCanMessage(&ctx,&h,d);h.IDE=0;h.RTR=2;OnCanMessage(&ctx,&h,d);h.RTR=0;
 assert(old==dummy.updates);
 Model device;
 for(int i=0;i<5;i++){tickCount+=5;bc_ref::tick(true);assert(!sent.dlc);}
 fiber(1,out);assert(out[1]==1);
 FILE*f=std::fopen("transcript.txt","wb");assert(f);
 for(int i=0;i<20;i++){
  tickCount+=5;sent={};bc_ref::tick(true);if(!sent.dlc)continue;
  assert(sent.id==bcan::Node);auto rr=device.answer(sent);assert(!device.wrote);
  h.StdId=sent.id;h.DLC=rr.dlc;
  std::fprintf(f,"%u %03X ",tickCount,sent.id);
  for(unsigned z=0;z<sent.dlc;z++)std::fprintf(f,"%02X",sent.d[z]);
  std::fprintf(f," ");for(unsigned z=0;z<rr.dlc;z++)std::fprintf(f,"%02X",rr.d[z]);
  std::fprintf(f,"\n");
  assert(tx_guard(&hcan1,&h,rr.d)!=0);
  OnCanMessage(&ctx,&h,rr.d);assert(dummy.updates==old);
 }
 std::fclose(f);
 assert(device.polls==15&&device.wrote==0);fiber(0,out);assert(out[2]==2&&out[3]==0&&bcan::le(out+4)==32767&&bcan::le(out+12)==65535);
 assert(bcan::le(out+14)==120&&bcan::le(out+16)==22160);
 FILE*bytes=std::fopen("ref_samples.bin","wb");assert(bytes);std::fwrite(out,1,30,bytes);
 auto tk=bcan::le(out+6);fiber(8,out);assert(out[1]==0x88&&out[2]==0x16&&out[7]==0x20&&bcan::le(out+26)==bcan::Node);
 std::fwrite(out,1,30,bytes);std::fclose(bytes);
 fiber(2,out,tk,3300);assert(out[1]==2);
 assert(dummy.BCanExchange(d,8,out,29)==0);
 assert(dummy.BCanExchange(d,8,out,30)==30&&out[1]==4);
 tickCount+=100;fiber(0,out);assert(!(out[25]&8));
 dummy.standbyPower.current=StandbyPower::Asleep;
 fiber(1,out);assert(out[1]==2);
 std::puts("PASS actual dispatcher, all 2048 standard IDs, observer TX gate, Fibre vB7, standby and 15 read-only exchanges");
 return 0;
}
