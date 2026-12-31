#include "communication.hpp"
#include "can.h"
#include "dummy_robot.h"
#include "instances/bcan_ref.hpp"
#include "instances/bcan_profile.hpp"
#if !defined(DUMMY_DIRECTED_IDLE_CAN) || !defined(DUMMY_STANDBY_POWER) || !defined(DUMMY_RGB_RING)
#error Use combined profile for the same REF Fibre directory
#endif
namespace bc_ref {
using namespace bcan;
Axis node(bc_profile::p,bc_profile::writes);
volatile uint32_t rejected=0;
struct Guard {
 uint32_t mask;
 Guard():mask(__get_PRIMASK()){__disable_irq();}
 ~Guard(){__set_PRIMASK(mask);}
};
void disable(){
 Guard lock;
 node.shutdown();
}
void rx(uint32_t id,bool ext,bool remote,uint32_t dlc,const uint8_t* data){
 Guard lock;
 if(!node.receive(HAL_GetTick(),id,ext,remote,dlc,data))++rejected;
}
// A short dispatch guard prevents a USB stop racing a prepared move.
// Only nonblocking TX in the control task. An ISR never blocks on a packet.
void tick(bool awake){
 const uint32_t now=HAL_GetTick();
 const bool bus=(HAL_CAN_GetError(&hcan1)&(HAL_CAN_ERROR_BOF|HAL_CAN_ERROR_EPV))==0;
 Frame f;
 {
  Guard lock;
  f=node.service(now,awake,bus);
 }
 if(!f.dlc)return;
 if(!send(f)){
  Guard lock;
  node.notSent(now);
 }
}
}
size_t DummyRobot::BCanExchange(const uint8_t*in,size_t len,uint8_t*out,size_t cap){
 using namespace bcan;
 if(!out||cap<30)return 0;
 bool awake=standbyPower.status()==StandbyPower::Awake;
 bc_ref::Guard lock;
 uint32_t now=HAL_GetTick();
 Result r=Result::Read;
 if(len==8&&in&&in[0]==Wire&&in[1]==8&&!le(in+2)&&!le(in+4)&&!in[6]&&check8(in,7)==in[7]){
    return bc_ref::node.details(out,cap);
 }
 if(len){
  if(!in||len!=8||in[0]!=Wire||in[6]||check8(in,7)!=in[7]||in[1]>uint8_t(Op::Clear))r=Result::Invalid;
  else r=bc_ref::node.command(now,Op(in[1]),le(in+2),le(in+4),awake);
 }
 return bc_ref::node.pack(now,r,out,cap);
}
