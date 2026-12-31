#include "communication.hpp"
#include "dummy_robot.h"
#include "instances/gv5_ref.hpp"
#if !defined(DUMMY_DIRECTED_IDLE_CAN) || !defined(DUMMY_STANDBY_POWER) || !defined(DUMMY_RGB_RING)
#error GV5 requires the combined profile to preserve endpoint numbering
#endif
namespace gv5ref {
gv5::Receive inbox;
void age(){
    const uint32_t before=__get_PRIMASK();
    __disable_irq();
    inbox.expire(HAL_GetTick());
    __set_PRIMASK(before);
}
static gv5::Snapshot snap(uint32_t& now){
    const uint32_t before=__get_PRIMASK();
    __disable_irq();
    now=HAL_GetTick();
    inbox.expire(now);
    auto s=inbox.ready;
    __set_PRIMASK(before);
    return s;
}
void disable(){
    auto f=gv5::Cmd{gv5::Op::Off,0,0,0}.encode();
    (void)try_send(f.data);
}
}
size_t DummyRobot::GV5Exchange(const uint8_t *in,size_t len,uint8_t *out,size_t cap){
    if(!out||cap<30)return 0;
    using namespace gv5;
    uint32_t now=0;
    const Snapshot s=gv5ref::snap(now);
    Reply result=Reply::Read;
    if(len){
        Cmd c;
        if(len!=8||!Cmd::parse(RX,false,false,len,in,c))result=Reply::Rejected;
        else if(c.op!=Op::Off&&c.op!=Op::Query&&
                (!s.valid||s.age(now)>=NewCmdAge||u16(s.data[0]+4)!=c.ticket))result=Reply::Stale;
        else if(c.op==Op::LoadPrepare||c.op==Op::LoadOn||c.op==Op::LoadHold){
            if(standbyPower.status()!=StandbyPower::Awake||(s.data[0][2]&(DriveBuild|Calibrated)))
                result=Reply::Rejected;
            else result=gv5ref::try_send(in)?Reply::Queued:Reply::Busy;
        }
        else if(c.op!=Op::Off&&c.op!=Op::Query&&c.op!=Op::Clear&&
                (standbyPower.status()!=StandbyPower::Awake||
                 (s.data[0][2]&(DriveBuild|Calibrated))!=(DriveBuild|Calibrated)))result=Reply::Rejected;
        else result=gv5ref::try_send(in)?Reply::Queued:Reply::Busy;
    }
    return s.pack(now,result,out,cap);
}
