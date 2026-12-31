"""Build two independent PC executables. The candidate extends the prior travel precheck.
No device interface, no motion binary, no changes to existing firmware sources.
"""
import json,sys,difflib,hashlib,subprocess,shutil,os,importlib.util
from pathlib import Path
D=Path(__file__).resolve().parent
P=D.parent
W=P/'work/source_audit/tests';W.mkdir(parents=True,exist_ok=True)
A=W/'review-source'
A.mkdir(parents=True,exist_ok=True)
def once(s,a,b):
    assert s.count(a)==1,a[:95]
    return s.replace(a,b)
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def read(f):return f.read_text('utf8')
def write(f,s):f.write_text(s,encoding='utf8',newline='\n')
def run(cmd):
    z=subprocess.run(list(map(str,cmd)),cwd=W,timeout=135,capture_output=True,text=True,errors='replace')
    if z.returncode:raise RuntimeError((z.returncode,z.stdout[-614:],z.stderr[-950:]))
    return z.stdout.strip()
def staged():
    # Regenerate the previous time-budget candidate without touching its stored results.
    cp=P/'commissioning/verify.py'
    spec=importlib.util.spec_from_file_location('commissioning_offline',cp)
    mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    mod.HERE=A;mod.STAGE=A
    shutil.copyfile(P/'commissioning/grasp_budget.hpp',A/'grasp_budget.hpp')
    mod.patch()
    assert sha(A/'controller-review.patch')==sha(P/'commissioning/controller-review.patch')
    name='bcan_controller.hpp'
    src=read(A/name)
    src=once(src,' bool waitingProgress=false;', ''' bool waitingProgress=false;
 // Cross-check observations only. Do not estimate a force or extend the hold deadline.
 bool hasClosingStep=false,qualifiedPair=false,needFirstPower=false;
 bool awaitStopScan=false;
 uint8_t postStopMask=0;
 int32_t stopPosition=0;
 uint32_t previousAngleStamp=0;
 int32_t previousContactPosition=0;
 void checkContact(uint32_t now){
  if(mode!=Mode::Moving||!grasp)return;
  if(needFirstPower){
   // Ignore a pre-existing transaction, even when the USB command shares its tick.
   if(txn==started || uint32_t(txn-started)>grasp_budget::DeadlineMs)return;
   needFirstPower=false;
   if(stat.ma>=p.contact_ma && stat.ma<p.cut_ma){abortMotion(Fault::Unexpected);return;}
  }
  if(stat.ma<p.contact_ma||stat.ma>=p.cut_ma){
   contactSamples=0;qualifiedPair=false;return;
  }
  const uint32_t stamp=stat.seen[0];
  // Require recent position data from a different response for each current observation.
  const bool paired=(now-stamp<=ReplyMs)&&(!contactSamples||stamp!=previousAngleStamp);
  const int advance=stat.count-mark;
  const bool directed=hasClosingStep&&((need<0&&advance<=-4)||(need>0&&advance>=4))
                        &&mag(advance)<=mag(need)+38;
  if(contactSamples==0)qualifiedPair=paired;
  else qualifiedPair=qualifiedPair&&paired&&mag(stat.count-previousContactPosition)<=2;
  previousContactPosition=stat.count;previousAngleStamp=stamp;
  if(++contactSamples<3)return;
  // Three current readings alone cannot establish contact. Contradictions fail closed.
  if(!qualifiedPair||!directed||mag(stat.rpm)>2||stat.state!=1||!stat.recent(now)){
   abortMotion(Fault::Unexpected);return;
  }
  mode=Mode::Touch;awaitStopScan=false;
 }''')
    src=once(src,'waitingProgress=false;settled=contactSamples=0;', 'waitingProgress=hasClosingStep=qualifiedPair=false;needFirstPower=grasp;settled=contactSamples=0;')
    src=once(src,'if(mode!=Mode::Moving||sample!=0)return nextRead();','if(mode!=Mode::Moving||sample!=0||(grasp&&needFirstPower))return nextRead();')
    src=once(src,'else if(mode==Mode::Moving){waitingProgress=true;sample=0;}', 'else if(mode==Mode::Moving){waitingProgress=true;hasClosingStep=grasp;sample=0;}')
    src=once(src,'''    if(mode==Mode::Moving&&grasp){
     if(stat.ma>=p.contact_ma&&mag(stat.rpm)<=2){if(++contactSamples>=3)mode=Mode::Touch;}else contactSamples=0;
    }''','''    checkContact(now);''')
    src=once(src,'if(mode==Mode::Touch)return stop();','if(mode==Mode::Touch)return awaitStopScan?nextRead():stop();')
    src=once(src,'if(mode==Mode::Contact&&now-contactAt>=1500)', 'if((mode==Mode::Contact||(mode==Mode::Touch&&awaitStopScan))&&now-contactAt>=1500)')
    src=once(src,'if(mode==Mode::Touch){mode=Mode::Contact;contactAt=now;waitingProgress=false;sample=0;}', '''if(mode==Mode::Touch){
    // F4=1 means "stopping started", not "stopped". Even F4=2 must be cross-checked.
    // Keep the round-robin index so the oldest observation is refreshed first.
    awaitStopScan=true;postStopMask=0;stopPosition=stat.count;
    contactAt=now;waitingProgress=false;
   }''')
    src=once(src,'''  assess(now);
  return true;''','''  assess(now);
  if(mode==Mode::Touch&&awaitStopScan&&k>=9){
   postStopMask|=uint8_t(1u<<(k-9));
   if(postStopMask==0x3fu){
    if(!stat.recent(now)||!stat.active||stat.stall||mag(stat.count-stopPosition)>2||
       mag(stat.rpm)>1||stat.state!=1||stat.ma<p.contact_ma||stat.ma>=p.cut_ma){
     abortMotion(Fault::Unexpected);return true;
    }
    awaitStopScan=false;mode=Mode::Contact;
   }
  }
  return true;''')
    write(A/name,src)
    def diff(a,b,f):
        return ''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='a/firmware/'+f if a else '/dev/null',tofile='b/firmware/'+f))
    write(D/'contact-review.patch',diff(read(P/'firmware'/name),src,name)+diff('',read(A/'grasp_budget.hpp'),'grasp_budget.hpp'))
    return A
def main():
    base=P/'firmware'
    orig={q:sha(base/q)for q in ['bcan_controller.hpp','bcan_wire.hpp','test/control_test.cpp']}
    status={}
    for name,folder in [('baseline',base),('review',staged())]:
        exe=W/(name+'.exe')
        run(['g++','-std=c++17','-O2','-static','-Wall','-Wextra','-Werror','-I'+str(folder),D/'load_faults.cpp','-o',exe])
        status[name]=run([exe,D/(name+'.csv'),D/(name+'_trace.csv')])
        print(name,status[name],flush=True)
    tool=Path(os.getenv('ARM_GPP',Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin/arm-none-eabi-g++.exe'))
    write(A/'check.cpp','''#include "bcan_controller.hpp"
extern "C" unsigned recv_check(bcan::Axis &x,uint32_t t,const bcan::Frame &m) {
 return x.receive(t,m.id,false,false,m.dlc,m.d);
}
extern "C" unsigned plan_check(bcan::Axis &x,uint32_t now,unsigned gap,uint16_t token) {
 return unsigned(x.command(now,bcan::Op::Grasp,token,gap));
}
''')
    run([tool,'-Os','-Wall','-Werror','-std=c++17','-mcpu=cortex-m4','-mthumb','-mfloat-abi=hard','-mfpu=fpv4-sp-d16','-ffreestanding','-fno-exceptions','-fno-rtti','-c',A/'check.cpp','-o',A/'check.o'])
    status.update(arm_compiler=run([tool,'--version']).splitlines()[0],arm_check='object only',original_sources=orig,patch_sha256=sha(D/'contact-review.patch'),live_device=False)
    assert all(sha(base/k)==h for k,h in orig.items())
    write(D/'build-tests.json',json.dumps(status,ensure_ascii=False,indent=2)+'\n')
    print('ARM check passed. No image linked from test candidate.')
if __name__=='__main__':main()
