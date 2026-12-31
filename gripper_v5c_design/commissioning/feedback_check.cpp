// Host-only replay against the shipped B-CAN parser. No USB, serial or CAN peripheral.
// Reuse the synthetic motor from the existing regression suite in memory.
#define main original_bcan_tests
#include "../firmware/test/control_test.cpp"
#undef main
#include <fstream>

int main() {
    // Two literal examples from the Makerbase CAN v1.0.9 manual p.40 (not bench samples).
    const uint8_t examples[][6]={{0x38,0x57,0x83,0x00,0x0A,0x1D},{0x38,0x57,0x5D,0x01,0x8D,0x7B}};
    const int expectedMV[]={22403,22365},expectedMA[]={10,397};
    for(unsigned j=0;j<2;++j) {
        T(sum(1,examples[j],5)==examples[j][5]);
        Reply r;
        T(!parse(1,false,false,6,examples[j],r)); // Our board address is not the example address.
        Frame f; f.dlc=6;std::memcpy(f.d,examples[j],6);
        f=seal(f); // Adjust example checksum for the isolated synthetic node.
        T(parse(Node,false,false,f.dlc,f.d,r));
        T(r.code==Code::Power&&r.value==expectedMV[j]&&r.aux==expectedMA[j]);
        Frame shortFrame=f;shortFrame.dlc=5;shortFrame=seal(shortFrame);
        T(!parse(Node,false,false,shortFrame.dlc,shortFrame.d,r));
        auto bad=f;bad.d[4]^=1;
        T(!parse(Node,false,false,bad.dlc,bad.d,r));
        T(!parse(Node,true,false,f.dlc,f.d,r)&&!parse(Node,false,true,f.dlc,f.d,r));
    }
    // 48-bit signed position field with the existing controller's ±2,000,000-count limit.
    for(int i=-2000000;i<=2000000;i+=997) {
        auto f=response(Code::Angle,i);Reply r;
        T(parse(Node,false,false,f.dlc,f.d,r));
        T(r.value==i && r.aux==((i%16384+16384)%16384));
    }
    for(int i:{-2000001,2000001}){auto f=response(Code::Angle,i);Reply r;T(!parse(Node,false,false,f.dlc,f.d,r));}
    for(int i:{0,1,599,600,1250,3000,65534,65535}) {
        auto f=response(Code::Power,22100,i);Reply r;
        T(parse(Node,false,false,f.dlc,f.d,r)==(i!=65535));
        if(i!=65535)T(r.aux==i);
    }
    // A locked/uncommissioned profile must pass measured values to the host, without motion or a gap estimate.
    std::ofstream file("feedback_replay.bin",std::ios::binary);
    for(unsigned k=0;k<2;++k){
        Axis a(Profile{},false);Model hw;
        hw.angle=k?0x7FF0:-16;hw.voltage=expectedMV[k];hw.ma=expectedMA[k];
        T(a.command(0,Op::Probe)==Result::Accepted);
        int queries=0;
        for(int now=5;now<=300;now+=5) {
            auto f=a.service(now);
            if(!f.dlc)continue;
            ++queries;T(permitted(f.id,false,false,f.dlc,f.d,false));
            auto r=hw.answer(f);T(a.receive(now,r.id,false,false,r.dlc,r.d));
            if(queries==15){
                uint8_t out[30];T(a.pack(now,Result::Read,out,30)==30);
                T(le(out+12)==Unknown && !a.authorized());
                file.write(reinterpret_cast<char*>(out),30);
            }
        }
        T(queries==15 && a.state()==Mode::Idle && !hw.on && !hw.wrote && !a.status().recent(300));
    }
    file.close();
    // Measure actual query scheduling in a synthetic READY instance, not the observer.
    Fixture x; x.arm();
    // arm() has already obtained one angle in the next cycle. Finish its remaining five queries.
    x.run(5);const uint32_t t0=x.now;
    unsigned angle=0,power=0,lastAngle=0,lastPower=0;
    for(int j=0;j<1200;++j) {
        x.now+=5;
        if(j%8==0)T(x.a.command(x.now,Op::Keep,x.tag())==Result::Accepted);
        auto f=x.a.service(x.now);
        T(f.dlc&&permitted(f.id,false,false,f.dlc,f.d,false));
        if(f.d[0]==0x31) {if(angle)T(x.now-lastAngle==30);++angle;lastAngle=x.now;}
        if(f.d[0]==0x38) {if(power)T(x.now-lastPower==30);++power;lastPower=x.now;T(x.now-lastAngle==5);}
        x.message(f);T(x.a.error()==Fault::OK);
    }
    T(angle==200&&power==200&&x.now-t0==6000);
    std::printf("PASS checks=%u Angle=%u Power=%u period_ms=30 offset_ms=5\n",ntest,angle,power);
    return 0;
}
