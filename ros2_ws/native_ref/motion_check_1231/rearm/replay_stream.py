"""Replay the previously recorded J1 packets against both StreamTick bodies.
No USB session, motion, or external ROS connections. Periodic 5 ms servo ticks
and CAN arrivals are simulated. Measured joint feedback is held between logs.
"""
from pathlib import Path
import importlib.util
import json
import math
import os
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
FIRMWARE = REPO / 'K230_Dummy_USB/firmware/dummy-ref-core-fw'
LOG = HERE.parents[1] / 'commission/j1-result3.json'
TEST_MOD = FIRMWARE/'host_tests/test_rest_hold.py'
spec = importlib.util.spec_from_file_location("rest_hold_test", TEST_MOD)
host = importlib.util.module_from_spec(spec)
spec.loader.exec_module(host)

REPLAY = r"""
struct Input { int seq; unsigned micros; Joints goal, feedback; };
int main(){
    DummyRobot r;
    const float lo[]={-170,-75,35,-180,-120,-720},hi[]={170,90,180,180,120,720};
    r.streamCtrl.SetLimits(lo,hi);
    stream::Config cfg;
    cfg.timeoutUs=250000; cfg.maxVel=5; cfg.maxAcc=20; cfg.catchUp=5.f;
    assert(r.streamCtrl.Begin(r.currentJoints.a,now,cfg));
    const unsigned begin=now;
    Input frames[256];
    for(auto &x:frames){
        assert(std::scanf("%d%u",&x.seq,&x.micros)==2);
        for(float &g:x.goal.a) assert(std::scanf("%f",&g)==1);
        for(float &q:x.feedback.a) assert(std::scanf("%f",&q)==1);
    }
    int n=0;
    bool stop=false;
    while(now-begin<6000000 && r.commandMode==r.COMMAND_STREAM){
        const unsigned elapsed=now-begin;
        while(n<256 && frames[n].micros<=elapsed){
            auto &f=frames[n++];
            assert(n==f.seq);
            r.currentJoints=f.feedback;
            stream::Command c{};
            c.seq=n;
            std::copy_n(f.goal.a,6,c.q);
            assert(r.streamCtrl.Submit(c,now));
        }
        if(!stop && n==256 && elapsed>=frames[255].micros+5000){
            r.streamCtrl.RequestStop();
            stop=true;
        }
        for(int i=1;i<=6;i++)r.motors[i].lastReplyUs=now-1000;
        r.StreamTick();
        assert(!critical && !r.streamFault && r.isEnabled);
        assert(!r.streamRejected && !r.streamWatchdog && !r.streamClamped);
        std::printf("%u %u %d",elapsed,r.streamAccepted,r.commandMode);
        for(float a:r.targetJoints.a) std::printf(" %.9g",a);
        for(float a:r.dynamicJointSpeeds.a) std::printf(" %.9g",a);
        std::printf("\n");
        now+=5000;
    }
    assert(stop && n==256 && r.streamAccepted==256 && r.modeChanges==1);
    assert(r.commandMode==r.DEFAULT_COMMAND_MODE && !r.streamFault);
    assert(r.streamCtrl.GetState()==stream::STATE_IDLE);
}
"""

def run(src, data):
    code = host.HARNESS + '\n' + host.extract(src, 'void DummyRobot::MoveJoints(')
    code += '\n' + host.extract(src,'void DummyRobot::StreamTick()') + '\n' + REPLAY
    with tempfile.TemporaryDirectory() as t:
        cpp=Path(t)/'replay.cpp'
        exe=Path(t)/'replay.exe'
        cpp.write_text(code,encoding='utf8')
        subprocess.run([os.getenv('HOST_CXX','g++'),'-std=c++17','-Ofast','-static',
                        '-I',str(FIRMWARE/'Robot'),str(cpp),
                        str(FIRMWARE/'Robot/instances/stream_controller.cpp'),'-o',str(exe)],
                       timeout=90,check=True)
        res=subprocess.run([str(exe)],text=True,input=data,stdout=subprocess.PIPE,timeout=20,check=True)
    return [list(map(float,row.split())) for row in res.stdout.splitlines()]

def main():
    log=json.loads(LOG.read_bytes())
    assert not log['simulated'] and log['sent']==256 and log['stop_confirmed']
    frames=log['samples'][1:]
    assert len(frames)==256
    def row(p):
        assert p['state']==1 and p['fault']==0 and p['index']==p['seq']
        goal=[round(g*10000)/10000 for g in p['goal']]
        return ' '.join(map(str,[p['seq'],round(p['t']*1e6),*goal,*p['q']]))
    stream='\n'.join(map(row,frames))+'\n'
    old=run((HERE/'before-dummy_robot.cpp.txt').read_text(encoding='utf8'),stream)
    new=run((FIRMWARE/'Robot/instances/dummy_robot.cpp').read_text(encoding='utf8'),stream)
    assert len(old)==len(new)>1000 and all(len(r)==15 for r in new)
    assert old[:-1]==new[:-1]
    assert old[-1][:9]==new[-1][:9] and old[-1][12:]==new[-1][12:]
    assert all(abs(x-5*50/360)<1e-6 for x in old[-1][9:12])
    assert all(x==.5 for x in new[-1][9:12])
    assert all(0<b<=a for a,b in zip(old[-1][9:],new[-1][9:]))
    assert max(abs(x-y) for x,y in zip(new[-1][3:9],[0,-75,180,0,0,0]))<=.01
    result={'simulated':True,'source':'commission/j1-result3.json','accepted_commands':int(new[-1][1]),
            'ticks':len(new),'identical_active_ticks':len(new)-1,'targets_unchanged':True,
            'last_target_deg':new[-1][3:9],'old_hold_rps':old[-1][9:],'new_hold_rps':new[-1][9:],
            'peak_reference_j1_deg':max(p[3] for p in new),'only_changed_axes':['J1','J2','J3']}
    (HERE/'stream_replay.json').write_text(json.dumps(result,indent=2),encoding='utf8')
    print(result)

if __name__=='__main__':
    main()
