
using Six=std::array<float,6>;
constexpr Six backstop={-.0006f,-77.8481f,182.6869f,.0325f,.0338f,.1898f};
constexpr Six instant={-.09f,-77.6841f,182.8097f,.14f,-.14f,.49f};
constexpr Six refused={-2.0077f,-77.6841f,182.8097f,1.0439f,.1669f,-8.7117f};
constexpr Six restPoint={0,-75,180,0,0,0};
constexpr int sign[6]={1,-1,1,-1,-1,1};
constexpr int units=200*256;
constexpr int accel10[6]={75,50,100,100,100,100};

struct Lab {
    u32 now;
    Six q;
    unsigned tickCount=0;
    uint8_t finished=0x7e;
    bool heartbeat=true;
    int frozen=-1;
    Lab(Six input=backstop,u32 start=100000) : now(start),q(input) {
        CHECK(critical==0);
        dummy.~DummyRobot();
        new (&dummy) DummyRobot();
        context1=CAN_context{};
        idle_can::diag=idle_can::Diagnostics{};
        shadow=ref_lab::Shadow{};
        shadow.cancel();
    }
    void sendResponse(int i,u32 ageUs=1000u, unsigned dlc=8, int finishOverride=-1) {
        // Host memory, not a device: feed the same parser used by the firmware.
        clock_us=now-ageUs;
        CAN_RxHeaderTypeDef head;
        head.StdId=((i+1)<<7)|0x23u; head.DLC=dlc;
        uint8_t packet[8]{};
        const float position=(q[i]-restPoint[i])*sign[i]*ratio[i]/360.f;
        std::memcpy(packet,&position,4);
        packet[4]=finishOverride<0 ? ((finished>>(i+1))&1) : finishOverride;
        OnCanMessage(&context1,&head,packet);
        clock_us=now;
    }
    void pollStatus() {
        uint8_t packet[30]{};
        CHECK(dummy.StreamState(nullptr,0,packet,sizeof(packet))==sizeof(packet));
        uint16_t flags;
        std::memcpy(&flags,packet+6,sizeof(flags));
        CHECK((flags&1u)==0 && !dummy.isEnabled);
    }
    void readAndTick(u32 delta=5000, bool refresh=true, int age=1000) {
        now+=delta;
        clock_us=now;
        if(refresh)for(int j=0;j<6;++j) if(j!=frozen)sendResponse(j,age);
        if(heartbeat && tickCount%8==0)pollStatus();
        ++tickCount;
        pulses=1;
        try { ThreadControlLoopFixUpdate(nullptr); CHECK(false); }
        catch(const ReturnToTest&) {}
        CHECK(critical==0 && !dummy.isEnabled && (shadowTrace.generation&1u)==0);
        CHECK(shadowTrace.identity==ref_lab::magic);
        CHECK(shadowTrace.valid==shadow.latest().valid);
        CHECK(shadowTrace.phase==uint8_t(shadow.inspect().phase()));
        CHECK(!shadowTrace.settled || shadow.inspect().phase()==Phase::Hold);
        if(!shadowTrace.valid)for(int j=0;j<6;j++)CHECK(shadowTrace.reference[j]==0 && shadowTrace.motorRps[j]==0);
    }
    void warm(unsigned count=48) {
        for(unsigned k=0;k<count;k++){
            readAndTick();
            CHECK(!shadowTrace.valid && shadow.inspect().phase()==Phase::Off);
        }
    }
    void request() {clock_us=now;dummy.SetEnable(true);}
    void begin() {
        warm();CHECK(shadow.inspect().votes()>=6);
        request();CHECK(shadow.inspect().phase()==Phase::Pending && !shadow.latest().valid);
        readAndTick();CHECK(shadowTrace.first && shadowTrace.valid && !shadowTrace.settled);
        for(unsigned j=0;j<6;j++){
            const float expect=(j==1||j==2)?restPoint[j]:q[j];
            CHECK(std::fabs(shadowTrace.reference[j]-expect)<.0001f);
        }
    }
    void expectFault(Reason r) {
        ++faults;
        CHECK(shadow.inspect().phase()==Phase::Fault);
        if(shadow.inspect().fault()!=r)
            std::fprintf(stderr,"observed reason %u; expected %u\n",unsigned(shadow.inspect().fault()),unsigned(r));
        CHECK(shadow.inspect().fault()==r && !shadowTrace.valid && !shadow.latest().valid);
        const auto n=shadow.inspect().denied();
        dummy.SetEnable(false);request();
        CHECK(shadow.inspect().phase()==Phase::Fault && shadow.inspect().denied()==n+1);
        for(int k=0;k<8;k++)readAndTick();
        CHECK(shadow.inspect().fault()==r && !shadowTrace.valid);
    }
};

struct Tracker {
    MotionPlanner p;
    MotionPlanner::Config_t cfg{};
    float unit=0,origin=0;
    float peak=0;
    int target=0;
    void init(unsigned j, float q) {
        unit=sign[j]*360.f/(ratio[j]*units);
        origin=restPoint[j];
        cfg.ratedCurrentAcc=2000;
        cfg.ratedVelocity=30*units;cfg.ratedVelocityAcc=1000*units;
        p.AttachConfig(&cfg);
        cfg.ratedVelocityAcc=units*accel10[j]/10;
        p.positionTracker.SetVelocityAcc(cfg.ratedVelocityAcc);
        p.positionTracker.NewTask(int(std::lround((q-origin)/unit)),0);
    }
    void drive(unsigned j,float dest,float rps,int ticks) {
        const u32 previous=dataSink.count;
        dummy.motors[j+1].SetAngleWithVelocityLimit(dest-origin,rps);
        CHECK(dataSink.count==previous+1 && dataSink.lastId==((j+1)<<7 | 7u));
        CHECK(dataSink.motorRps==rps && std::isfinite(dataSink.revolutions));
        const float echo=origin+dataSink.revolutions*float(sign[j])*360.f/ratio[j];
        CHECK(std::fabs(echo-dest)<.0001f);
        target=int((dest-origin)*float(sign[j])/360.f*float(ratio[j])*units);
        CHECK(int(dataSink.revolutions*units)==target);
        cfg.ratedVelocity=int(dataSink.motorRps*units);
        CHECK(cfg.ratedVelocity>0);
        for(int k=0;k<ticks;k++){
            p.positionTracker.CalcSoftGoal(target);
            peak=std::max(peak,std::fabs(p.positionTracker.go_velocity*unit));
        }
    }
    float angle() const {return origin+p.positionTracker.go_location*unit;}
    bool done() const {
        return p.positionTracker.go_location==target && p.positionTracker.go_velocity==0;
    }
};
struct Metric {
    float elapsed=0,blendAt=0,verifyAt=0,maxRate=0;
    Six peak{};
    Six first{};
    Six firstCaps{};
    u32 frames=0;
};

Metric simulate(Six start,int seed,bool report=false){
    const bool noisy=seed>0;
    std::mt19937 gen(seed+189);
    // Cross both the 32-bit clock boundary and feedback counter boundary.
    Lab l(start,(seed%2)?0xfffb0000u:100000u);
    for(auto &axis:idle_can::diag.axis)axis.replies=0xffffffd0u;
    Tracker drives[6];
    for(int i=0;i<6;i++)drives[i].init(i,start[i]);
    l.begin();
    Metric m;
    Six previous{};
    u32 prevTime=l.now;
    bool gotBlend=false,gotVerify=false;
    const u32 base=l.now-5000;
    for(unsigned k=0;k<4802;++k){
        const auto frame=shadow.latest();
        if(!frame.valid)std::fprintf(stderr,"case %d frame %u, fault %u\n",seed,k,unsigned(shadow.inspect().fault()));
        CHECK(frame.valid && frame.frames==k+1 && frame.first==(k==0));
        CHECK(!dummy.isEnabled && !dummy.streamWatchdog && !dummy.streamClamped);
        CHECK(frame.time==l.now && frame.elapsed==l.now-base);
        if(frame.phase==Phase::Blend&&!gotBlend){gotBlend=true;m.blendAt=frame.elapsed*1e-6f;}
        if(frame.phase==Phase::Verify&&!gotVerify){gotVerify=true;m.verifyAt=frame.elapsed*1e-6f;}
        if(frame.phase==Phase::Hold) {
            CHECK(gotBlend && gotVerify && frame.settled && frame.elapsed>=1500000u);
            m.elapsed=frame.elapsed*1e-6f;
            m.frames=frame.frames;
            for(int i=0;i<6;i++){
                m.peak[i]=drives[i].peak;
                CHECK(frame.reference[i]==restPoint[i]);
                CHECK(m.peak[i] <= ((i==1||i==2)?3.6001f:1.0001f));
                CHECK(std::fabs(l.q[i]-restPoint[i])<.1f);
            }
            for(int h=0;h<20;h++){l.readAndTick();CHECK(shadowTrace.settled);}
            if(seed==0){
                l.finished=0;
                l.readAndTick();
                l.expectFault(Reason::HoldLost);
            }else{
                dummy.SetEnable(false);
                CHECK(!shadowTrace.valid && !shadow.active() && !dummy.isEnabled);
            }
            return m;
        }
        double step2=0;
        l.finished=0;
        const unsigned interval=noisy?4500u+unsigned(gen()%21u)*50u:5000u;
        for(int i=0;i<6;i++){
            const float x=frame.reference[i];
            CHECK(x>=ref_lab::lower[i] && x<=ref_lab::upper[i]);
            CHECK(frame.motorRps[i]>0 && frame.motorRps[i]<=dummy.dynamicJointSpeeds.a[i]);
            const bool load=i==1||i==2;
            CHECK(frame.motorRps[i]*360/ratio[i]<=(load?3.6001f:1.0001f));
            if(!k){m.first[i]=x;m.firstCaps[i]=frame.motorRps[i];}
            if(load)CHECK(x==restPoint[i]);
            else if(frame.phase==Phase::TakeUp)CHECK(std::fabs(x-start[i])<.00015f);
            if(k){
                CHECK(std::fabs(x-restPoint[i])<=std::fabs(previous[i]-restPoint[i])+.000001f);
                const double step=x-previous[i];step2+=step*step;
            }
            previous[i]=x;
            drives[i].drive(i,x,frame.motorRps[i],int(interval/50));
            l.q[i]=drives[i].angle();
            if(drives[i].done())l.finished|=1<<(i+1);
        }
        if(k){
            const double rate=std::sqrt(step2)*1.e6/(l.now-prevTime);
            CHECK(rate<=.8);m.maxRate=std::max(m.maxRate,float(rate));
        }
        prevTime=l.now;
        if(report && (k%4==0 || k<3)){
            std::printf("sample %u %u",frame.elapsed,unsigned(frame.phase));
            for(float x:frame.reference)std::printf(" %.8f",x);
            for(float x:l.q)std::printf(" %.8f",x);
            std::puts("");
        }
        l.readAndTick(interval,true,noisy?int(500+gen()%3400):1000);
    }
    CHECK(false);
    return {};
}
