// No external firmware endpoints. Tests run only on host-resident objects.
static unsigned rejections=0;
void rejected(Lab& l, Reason reason){
    l.request();
    CHECK(!shadow.active() && !shadowTrace.valid && !dummy.isEnabled);
    CHECK(shadow.inspect().phase()==Phase::Off);
    if(shadow.inspect().lastRequest()!=reason){
        std::fprintf(stderr,"expected refusal %u got %u\n",unsigned(reason),unsigned(shadow.inspect().lastRequest()));
    }
    CHECK(shadow.inspect().lastRequest()==reason);
    CHECK(!shadow.latest().first && !shadow.latest().settled);
    ++rejections;
}

void checkTrip(int line,Lab &l,Reason r){
    if(shadow.inspect().fault()!=r)
        std::fprintf(stderr,"case shadow_test.cpp line %d  tickCount=%u\n",line,l.tickCount);
    l.expectFault(r);
}
#define trip(l,r) checkTrip(__LINE__,l,r)

void admissionTests(){
    {Lab l;rejected(l,Reason::Telemetry);CHECK(!shadow.active()&&!dummy.isEnabled&&!shadowTrace.valid);}
    {Lab l;l.warm(40);rejected(l,Reason::Warming);l.warm();CHECK(!shadow.active());}
    {Lab l;l.heartbeat=false;l.warm();rejected(l,Reason::Telemetry);}
    {Lab l;l.warm();dummy.standbyPower.requested=true;rejected(l,Reason::Standby);}
    {Lab l;l.warm();dummy.commandMode=5;rejected(l,Reason::Mode);}
    {Lab l;l.warm();dummy.streamClamped=1;rejected(l,Reason::Telemetry);}
    {Lab l;l.warm();dummy.streamWatchdog=1;rejected(l,Reason::Telemetry);}
    {Lab l;l.warm();dummy.streamFault=1;rejected(l,Reason::Telemetry);}
    {Lab l;l.warm();dummy.hcan=nullptr;rejected(l,Reason::Telemetry);}
    {Lab l;l.warm();dummy.targetJoints.a[1]= -75.001f;rejected(l,Reason::Target);}
    {Lab l;l.warm();dummy.targetJoints.a[2]=180.001f;rejected(l,Reason::Target);}
    {Lab l;l.warm();l.now+=24000;rejected(l,Reason::Age);}
    {Lab l;l.warm();l.now+=500; l.q[5]+=.035f;l.sendResponse(5,900);rejected(l,Reason::Unsteady);}
    {Lab l;l.warm();l.now+=500;l.q[5]=-8;l.sendResponse(5,900);rejected(l,Reason::Position);}
    {Lab l;for(unsigned i=0;i<80;i++){l.q[5]=i%2?.0211f:0;l.readAndTick();}rejected(l,Reason::Warming);}
    {Lab l;l.warm();dummy.dynamicJointSpeeds.a[1]=.01f;rejected(l,Reason::Budget);}
    {Lab l(instant);l.warm();dummy.dynamicJointSpeeds.a[5]=.00002f;rejected(l,Reason::Budget);}
    {Lab l(refused);l.warm();rejected(l,Reason::Position);
     l.q=restPoint;l.warm();CHECK(!shadow.active());}
    for(int j:{0,3,4,5}){Lab l(instant);l.q[j]=refused[j];l.warm();rejected(l,Reason::Position);}
    for(int j=0;j<6;j++){
        {Lab l;l.warm();dummy.dynamicJointSpeeds.a[j]+=.001f;rejected(l,Reason::Speed);}
        {Lab l;l.warm();dummy.targetJoints.a[j]+=.1f;rejected(l,Reason::Target);}
        {Lab l;l.warm();dummy.motors[j+1].reduction=99;rejected(l,Reason::Ratio);}
        {Lab l;l.warm();dummy.motors[j+1].inverseDirection=!dummy.motors[j+1].inverseDirection;rejected(l,Reason::Telemetry);}
        {Lab l;l.warm();idle_can::diag.axis[j].seen=false;rejected(l,Reason::Age);}
        {Lab l;l.warm();dummy.motors[j+1].lastReplyUs=l.now-25000;rejected(l,Reason::Age);}
        for(float invalid:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),
                           -std::numeric_limits<float>::infinity()}){
            {Lab l;l.warm();dummy.currentJoints.a[j]=invalid;rejected(l,Reason::NotFinite);}
            {Lab l;l.warm();dummy.targetJoints.a[j]=invalid;rejected(l,Reason::NotFinite);}
            {Lab l;l.warm();dummy.dynamicJointSpeeds.a[j]=invalid;rejected(l,Reason::NotFinite);}
        }
    }
}

void interlockTests(){
    {Lab l;l.warm();l.request(); CHECK(shadow.active()&&!shadowTrace.valid);
     dummy.SetEnable(false);l.readAndTick();CHECK(!shadowTrace.valid && !shadow.active());
     rejected(l,Reason::Warming);}
    {Lab l;l.warm();l.request();l.q[5]+=.04f;l.readAndTick();trip(l,Reason::Unsteady);}
    {Lab l;l.warm();l.request();l.q[5]=-.501f;l.readAndTick();CHECK(!shadowTrace.valid);trip(l,Reason::Corridor);}
    {Lab l;l.warm();l.request();l.q[0]=.11f;l.readAndTick();trip(l,Reason::Position);}
    {Lab l;l.warm();l.request();l.readAndTick(25000);trip(l,Reason::Timing);}
    {Lab l;l.warm();l.request();l.readAndTick(0,false);trip(l,Reason::Timing);}
    {Lab l;l.begin();dummy.commandHandler.EmergencyStop();CHECK(dummy.commandHandler.clears==1);trip(l,Reason::Stop);}
    {Lab l;l.begin();dummy.SetEnable(false);CHECK(!shadowTrace.valid && !shadow.active());l.warm();
     CHECK(!shadow.active());l.request();l.readAndTick();CHECK(shadowTrace.first);}
    {Lab l;l.begin();dummy.standbyPower.requested=true;l.readAndTick();trip(l,Reason::Standby);}
    {Lab l;l.begin();uint8_t in=1,out=0;CHECK(dummy.StandbyCommand(&in,1,&out,1)==1);
     CHECK(out==StandbyPower::Denied&&!dummy.standbyPower.requested);dummy.SetEnable(false);}
    {Lab l;l.begin();dummy.commandMode=5;l.readAndTick();trip(l,Reason::Mode);}
    {Lab l;l.begin();dummy.streamFault=2;l.readAndTick();trip(l,Reason::Telemetry);}
    {Lab l;l.begin();context1.unexpected_errors++;l.readAndTick();trip(l,Reason::Telemetry);}
    {Lab l;l.begin();dummy.dynamicJointSpeeds.a[4]=.001f;l.readAndTick();trip(l,Reason::Changed);}
    {Lab l;l.begin();dummy.targetJoints.a[0]=.005f;l.readAndTick();trip(l,Reason::Changed);}
    {Lab l;l.begin();dummy.targetJoints.a[0]=4;l.readAndTick();trip(l,Reason::Target);}
    {Lab l;l.begin();dummy.motors[6].reduction=50;l.readAndTick();trip(l,Reason::Ratio);}
    {Lab l;l.begin();CHECK(!dummy.StreamBegin(250,5,20));trip(l,Reason::Conflict);}
    {Lab l;l.begin();uint8_t blob[30]{};CHECK(dummy.StreamExchange(nullptr,0,blob,30)==0);trip(l,Reason::Conflict);}
    {Lab l;l.begin();l.readAndTick(25000);trip(l,Reason::Timing);}
    {Lab l;l.begin();l.readAndTick(0,false);trip(l,Reason::Timing);}
    {Lab l;l.begin();l.readAndTick(0xffffffff,false);trip(l,Reason::Timing);}
    {Lab l;l.begin();l.heartbeat=false;for(int i=0;i<24;i++)l.readAndTick();trip(l,Reason::Missing);}
    {Lab l;l.begin();l.heartbeat=false;
     uint8_t out[30]{};
     for(int i=0;i<25;i++){dummy.StreamState(nullptr,0,out,10);l.readAndTick();}
     trip(l,Reason::Missing);}
    {Lab l;l.begin();l.heartbeat=false;
     for(int i=0;i<23;i++)l.readAndTick();
     CHECK(shadowTrace.valid);l.now+=5000;clock_us=l.now;l.pollStatus();trip(l,Reason::Missing);}
    {Lab l;l.begin();l.heartbeat=false;
     for(int i=0;i<23;i++)l.readAndTick();
     CHECK(shadowTrace.valid);l.now+=5000;clock_us=l.now;l.request();trip(l,Reason::Missing);}
    {Lab l;l.begin();l.q[5]+=7.2f;l.readAndTick();trip(l,Reason::Corridor);}
    {Lab l;l.begin();l.q[0]+=.15f;l.readAndTick();trip(l,Reason::Tracking);}
    {Lab l;l.begin();for(int i=0;i<510;i++){l.readAndTick();}trip(l,Reason::NoProgress);}
    {Lab l(restPoint);l.begin();l.finished=0;for(int i=0;i<505;i++)l.readAndTick();trip(l,Reason::NoProgress);}
    {Lab l;l.begin();l.finished=0;
     for(int i=0;i<14;i++)l.readAndTick();
     CHECK(shadow.inspect().phase()==Phase::TakeUp);
     auto g=shadowTrace.generation;auto n=shadowTrace.frames;
     for(int i=0;i<100;i++)l.request();
     CHECK(shadowTrace.generation==g && shadowTrace.frames==n && shadow.inspect().duplicates()==100);
     l.readAndTick();CHECK(shadowTrace.frames==n+1 && !shadowTrace.first);
     dummy.SetEnable(false);}
    for(int i=0;i<6;i++){
        {Lab l;l.begin();l.frozen=i;
         for(int n=0;n<4;n++){l.readAndTick();CHECK(shadowTrace.valid);}
         l.readAndTick();trip(l,Reason::Age);}
        {Lab l;l.begin();l.frozen=i;dummy.motors[i+1].lastReplyUs=l.now;l.readAndTick();trip(l,Reason::Sequence);}
        {Lab l;l.begin();l.frozen=i;idle_can::diag.axis[i].replies-=1;l.readAndTick();trip(l,Reason::Sequence);}
        {Lab l;l.begin();idle_can::diag.axis[i].staleEpisodes+=1;l.readAndTick();trip(l,Reason::Missing);}
        {Lab l;l.begin();l.sendResponse(i,1000,4);l.readAndTick();trip(l,Reason::Telemetry);}
        {Lab l;l.begin();l.sendResponse(i,1000,8,3);l.readAndTick();trip(l,Reason::Telemetry);}
        {Lab l;l.begin();l.q[i]=std::numeric_limits<float>::quiet_NaN();l.readAndTick();trip(l,Reason::Telemetry);}
        {Lab l;l.begin();l.q[i]=std::numeric_limits<float>::infinity();l.readAndTick();trip(l,Reason::Telemetry);}
    }
}

void verifyTests(){
    {Lab l(restPoint);l.begin();
     for(int i=0;i<65;i++)l.readAndTick();
     CHECK(shadow.inspect().phase()==Phase::Verify && !shadowTrace.settled);
     l.q[5]=.1688f;
     for(int i=0;i<510;i++)l.readAndTick();
     trip(l,Reason::NoProgress);}
    {Lab l(restPoint);l.begin();
     for(int i=0;i<70;i++)l.readAndTick();
     l.finished=0;
     for(int i=0;i<245;i++){l.readAndTick();CHECK(!shadowTrace.settled);}
     l.finished=0x7e;
     for(int i=0;i<40;i++){l.readAndTick();CHECK(!shadowTrace.settled);}
     l.readAndTick();CHECK(shadowTrace.settled);
     l.q[5]=.1688f;l.readAndTick();trip(l,Reason::HoldLost);}
    {Lab l(restPoint);l.begin();
     for(int i=0;i<320;i++)l.readAndTick();
     CHECK(shadowTrace.settled);
     l.request();l.readAndTick();
     CHECK(shadowTrace.settled && !shadowTrace.first && shadowTrace.duplicates==1);
     l.heartbeat=false;
     for(int i=0;i<25;i++)l.readAndTick();
     trip(l,Reason::Missing);}
}

void curveTests(){
    // Deliberately math-only. This does not call SetEnable or construct a controller request.
    float s[6],caps[]={50.f/360,.5f,.5f,50.f/360,50.f/360,1.f/360};
    std::copy(refused.begin(),refused.end(),s);
    ref_lab::Curve c;c.prepare(s,caps);
    CHECK(c.seconds>11 && c.seconds<12);
    float q[6],before[6]{};
    unsigned reached=0;
    for(u32 t=0;t<=12000000;t+=5000){
        c.point(s,t,q);double size=0.;
        for(int i=0;i<6;i++){
            CHECK(q[i]>=ref_lab::lower[i] && q[i]<=ref_lab::upper[i]);
            if(t) {double dx=q[i]-before[i];size+=dx*dx;}
            if(i==1||i==2)CHECK(q[i]==restPoint[i]);
            else if(t==0)CHECK(q[i]==s[i]);
            before[i]=q[i];
        }
        CHECK(size<=.004*.004);
        if(!reached && c.fraction(t)==1.f)reached=t;
    }
    CHECK(reached>11000000u && reached<12000000u);
    for(int i=0;i<6;i++)CHECK(q[i]==restPoint[i]);
    std::printf("curve %.6f %u\n",c.seconds,reached);
}


// Move the virtual experiment to a chosen phase without substituting motor
// traffic. Mirrored samples below are synthetic, distinct from the measured log.
void reach(Lab &l,Phase goal){
    l.begin();
    for(int c=0;c<600;++c) {
        if(shadow.inspect().phase()==goal) return;
        CHECK(shadow.latest().valid);
        std::copy_n(shadow.latest().reference,6,l.q.begin());
        l.readAndTick();
    }
    CHECK(false);
}
void additionalFaults(){
    for(Phase phase:{Phase::Blend, Phase::Verify, Phase::Hold}){
        {Lab l(instant);reach(l,phase);
         dummy.SetEnable(false);
         CHECK(!shadowTrace.valid && !shadow.active());
         l.warm();CHECK(!shadow.active() && !shadowTrace.valid);}
        {Lab l(instant);reach(l,phase);
         dummy.commandHandler.EmergencyStop();trip(l,Reason::Stop);}
        {Lab l(instant);reach(l,phase);
         l.heartbeat=false;
         for(int k=0;k<25;k++)l.readAndTick();
         trip(l,Reason::Missing);}
        {Lab l(instant);reach(l,phase);
         l.frozen=5;for(int k=0;k<5;k++)l.readAndTick();
         trip(l,Reason::Age);}
        {Lab l(instant);reach(l,phase);l.q[1]-=.2f;l.readAndTick();trip(l,Reason::Tracking);}
        {Lab l(instant);reach(l,phase);l.q[1]=0;l.readAndTick();trip(l,Reason::Corridor);}
        {Lab l(instant);reach(l,phase);
         auto g=shadowTrace.generation;
         for(int k=0;k<90;k++)l.request();
         CHECK(g==shadowTrace.generation && shadow.inspect().duplicates()==90);
         l.readAndTick();CHECK(shadow.latest().valid && !shadowTrace.first && shadowTrace.duplicates==90);
         dummy.SetEnable(false);}
        {Lab l(instant);reach(l,phase);l.sendResponse(0,250,8,2);l.readAndTick();trip(l,Reason::Telemetry);}
        {Lab l(instant);reach(l,phase);dummy.Reboot();trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.Homing();trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.Resting();trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.CalibrateHomeOffset();trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.StreamEnd();trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.SetCommandMode(3);trip(l,Reason::Conflict);}
        {Lab l(instant);reach(l,phase);dummy.SetJointSpeed(30);trip(l,Reason::Conflict);}
    }
    {Lab l(instant);reach(l,Phase::Blend);l.q[5]=instant[5];
     for(int i=0;i<900 && shadow.active();i++){
         for(int j=0;j<5;j++)l.q[j]=shadow.latest().reference[j];
         l.readAndTick();
     }
     trip(l,Reason::NoProgress);}
    {Lab l(instant);reach(l,Phase::Verify);l.q[5]=.1688f;
     for(int i=0;i<20;i++)l.readAndTick();
     CHECK(!shadowTrace.settled && shadowTrace.valid);
     l.q[5]=.0984f;
     for(int i=0;i<40;i++){l.readAndTick();CHECK(!shadowTrace.settled);}
     for(int i=0;i<300 && !shadowTrace.settled;i++)l.readAndTick();
     CHECK(shadowTrace.settled && shadowTrace.votes==6);dummy.SetEnable(false);}
    {Lab l(instant);reach(l,Phase::Verify);l.q[5]=.1688f;
     for(int i=0;i<510;i++){l.readAndTick();}trip(l,Reason::NoProgress);}
    {Lab l;l.begin();
     // Host polls alone cannot keep a lost control tick alive. Simulate a
     // 24 s scheduling blackout, continuing only passive status requests.
     for(unsigned k=0;k<600;k++){l.now+=40000;clock_us=l.now;l.pollStatus();}
     l.readAndTick();trip(l,Reason::Deadline);}
    {Lab l(instant);reach(l,Phase::Hold);l.q[5]+=.04f;l.readAndTick();trip(l,Reason::HoldLost);}
    {Lab l;l.begin();l.readAndTick(24999u);
     CHECK(shadowTrace.valid);l.readAndTick(25000u);trip(l,Reason::Timing);}
    {Lab l;l.begin();l.readAndTick(5000u,false);
     CHECK(shadowTrace.valid);l.now+=25000;clock_us=l.now;dummy.SetEnable(false);
     CHECK(!shadowTrace.valid && !shadow.active());}
    {Lab l;l.begin();l.heartbeat=false;
     for(int i=0;i<23;i++)l.readAndTick();
     l.now+=4999u;clock_us=l.now;l.pollStatus();l.readAndTick(1u);
     CHECK(shadowTrace.valid);dummy.SetEnable(false);}
}

int main(){
    admissionTests();
    interlockTests();
    verifyTests();
    additionalFaults();
    std::printf("standalone %u %u\n",rejections,faults);
    // Each real position sample is tested as an independent, frozen, ideal
    // sensor stream. This cannot approve or initiate a physical start.
    unsigned logRetests=0;
    for(const auto &pose:recorded){
        Lab l(pose);l.warm();rejected(l,Reason::Position);++logRetests;
    }
    std::printf("history %u\n",logRetests);
    curveTests();
    CHECK(dataSink.count==0);  // rejected, stopped or math-only trials never touched a serializer
    const auto main=simulate(backstop,0,true);
    std::printf("summary %.6f %.6f %.6f %.7f %u\n",main.elapsed,main.blendAt,main.verifyAt,main.maxRate,main.frames);
    for(int j=0;j<6;j++)
        std::printf("axis %d %.7f %.9f %.8f\n",j+1,main.first[j],main.firstCaps[j],main.peak[j]);
    std::mt19937 gen(806);
    constexpr float lo[6]={-.099f,-78.199f,179.951f,-.149f,-.149f,-.499f};
    constexpr float hi[6]={.099f,-74.951f,183.099f,.149f,.149f,.499f};
    float best=100,worst=0,maxRate=0;
    int count=0;
    for(int i=0;i<164;i++){
        Six q{};
        for(int j=0;j<6;j++)q[j]=i<64?((i&(1<<j))?hi[j]:lo[j]):std::uniform_real_distribution<float>(lo[j],hi[j])(gen);
        const auto result=simulate(q,i+1);count++;
        best=std::min(best,result.elapsed);worst=std::max(worst,result.elapsed);
        maxRate=std::max(maxRate,result.maxRate);
    }
    std::printf("batch %d %.6f %.6f %.7f %u %u\n",count,best,worst,maxRate,rejections,faults);
    std::printf("encoding %u\n",dataSink.count);
    std::puts("PASS integrated capture-only firmware");
}