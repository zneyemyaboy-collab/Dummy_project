
// All tests below call the firmware functions on the mock object only.
static bool same(const Joints &a,const Joints &b) {
    return !std::memcmp(&a,&b,sizeof(a));
}
void denied(DummyRobot &r){
    const auto old=r.dynamicJointSpeeds;
    const auto goal=r.targetJoints;
    r.SetEnable(true);
    assert(!critical && !r.isEnabled && same(old,r.dynamicJointSpeeds) && same(goal,r.targetJoints));
    for(const auto &m:r.motors)assert(!m.enables && !m.disables && !m.targets);
}
void allowed(DummyRobot &r){
    Joints before=r.dynamicJointSpeeds, goal=r.targetJoints;
    r.SetEnable(true);
    assert(!critical && r.isEnabled && r.motors[0].enables==1);
    assert(same(goal,r.targetJoints));
    r.SetEnable(true);
    assert(r.motors[0].enables==1);
    for(const auto &m:r.motors)assert(!m.targets);
    r.MoveJoints(r.targetJoints);
    for(int i=0;i<6;i++){
        auto &m=r.motors[i+1];
        assert(m.targets==1);
        assert(m.position==goal.a[i]-r.REST_POSE.a[i]);
        assert(m.limit>0 && m.limit<=before.a[i]);
        float joint=m.limit*360/r.motors[i+1].reduction;
        assert(joint<=((i==1||i==2)?3.60001f:1.00001f));
        assert(!m.enables && !m.disables);
    }
    r.SetEnable(false);
    assert(!r.isEnabled && r.motors[0].disables==1);
}
int main(){
    const Joints live={{-2.0077f,-77.6841f,182.8097f,1.0439f,.1669f,-8.7117f}};
    const Joints last={{-.0006f,-77.8481f,182.6869f,.0325f,.0338f,.1898f}};
    {DummyRobot r;r.currentJoints=live;denied(r);}
    for(unsigned j:{0u,3u,4u,5u}){
        DummyRobot r;
        r.currentJoints.a[j]=live.a[j];denied(r);
    }
    {DummyRobot r;r.currentJoints=last;allowed(r);}
    {DummyRobot r;r.currentJoints=last;r.dynamicJointSpeeds={{.01f,.1f,.1f,.01f,.01f,.001f}};allowed(r);}
    {DummyRobot r;r.currentJoints=last;r.dynamicJointSpeeds={{.5f,.5f,.5f,.69444f,.69444f,.01389f}};allowed(r);}
    {DummyRobot r;r.standbyPower.requested=true;denied(r);}
    {DummyRobot r;r.standbyPower.oledOff=true;denied(r);}
    {DummyRobot r;r.commandMode=5;denied(r);}
    {DummyRobot r;r.streamWatchdog=1;denied(r);}
    {DummyRobot r;r.streamClamped=1;denied(r);}
    {DummyRobot r;r.targetJoints.a[1]=-75.001f;denied(r);}
    {DummyRobot r;r.targetJoints.a[2]=180.001f;denied(r);}
    {DummyRobot r;r.currentJoints=live;r.streamWatchdog=1;r.commandMode=5;r.isEnabled=true;
     r.SetEnable(false);assert(!critical && !r.isEnabled && r.motors[0].disables==1 && !r.motors[0].enables);}
    for(int j=0;j<6;++j) {
        {DummyRobot r;r.motors[j+1].reduction=2;denied(r);}
        {DummyRobot r;r.motors[j+1].lastReplyUs=clock_us-25000u;denied(r);}
        {DummyRobot r;idle_can::diag.axis[j].seen=false;denied(r);}
        {DummyRobot r;r.motors[j+1].lastReplyUs=clock_us+1;denied(r);}
        {DummyRobot r;r.motors[j+1].lastReplyUs=clock_us-24999u;allowed(r);}
        {DummyRobot r;r.targetJoints.a[j]+=.012f;denied(r);}
        {DummyRobot r;r.dynamicJointSpeeds.a[j]=.0000001f;denied(r);}
        {DummyRobot r;r.dynamicJointSpeeds.a[j]+=.0001f;denied(r);}
        {DummyRobot r;r.currentJoints.a[j]=r.REST_POSE.a[j]+10;denied(r);}
        for(float f:{std::numeric_limits<float>::infinity(),-std::numeric_limits<float>::infinity(),
                     std::numeric_limits<float>::quiet_NaN()}) {
            {DummyRobot r;r.dynamicJointSpeeds.a[j]=f;denied(r);}
            {DummyRobot r;r.currentJoints.a[j]=f;denied(r);}
            {DummyRobot r;r.targetJoints.a[j]=f;denied(r);}
            {DummyRobot r;r.REST_POSE.a[j]=f;denied(r);}
        }
    }
    // Cross-check both sides of each allowed interval independently.
    const float lo[]={-.1f,-78.2f,179.95f,-.15f,-.15f,-.5f};
    const float hi[]={.1f,-74.95f,183.1f,.15f,.15f,.5f};
    for(int j=0;j<6;++j)for(float bound:{lo[j],hi[j]})for(float delta:{-.0002f,.0002f}){
        DummyRobot r;
        float q=bound+delta;
        r.currentJoints.a[j]=q;
        if(q>lo[j]&&q<hi[j])allowed(r);
        else denied(r);
    }
    std::mt19937 gen(4990);
    for(int i=0;i<10000;i++){
        DummyRobot r;
        for(int j=0;j<6;++j) {
            auto &x=r.dynamicJointSpeeds.a[j];
            x=std::uniform_real_distribution<float>(.0001f,x)(gen);
        }
        allowed(r);
    }
    std::puts("PASS active veto, previous pose, per-axis bounds, fresh data, faults, stop, 10000 speed sets");
}
