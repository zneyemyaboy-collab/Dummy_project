"""PC-only control candidate. Generates a two-file patch, tests it and compiles one ARM object.
Does not modify firmware sources, load a USB library or create a motion image.
"""
from pathlib import Path
import os,sys,json,csv,shutil,difflib,subprocess,hashlib,datetime,collections
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
STAGE=ROOT/'work'/'budget_preflight'
STAGE.mkdir(exist_ok=True,parents=True)
FW=ROOT/'firmware'
SIM=ROOT/'simulation'
def text(p):return p.read_text(encoding='utf8')
def save(p,s):p.write_text(s,encoding='utf8',newline='\n')
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def csvrows(p):
    with p.open('r',encoding='utf-8-sig')as f:return list(csv.DictReader(f))
def once(s,a,b):
    if s.count(a)!=1:raise ValueError('Source changed: '+a)
    return s.replace(a,b)
def patch():
    name='bcan_controller.hpp'
    original=text(FW/name)
    p=once(original,'#include "bcan_wire.hpp"','#include "bcan_wire.hpp"\n#include "grasp_budget.hpp"')
    p=once(p,'now-started>14000','now-started>grasp_budget::DeadlineMs')
    p=once(p,'if(mag(delta)<=38){','if(mag(delta)<=int(grasp_budget::Tolerance)){')
    p=once(p,'const bool finish=grasp&&mag(delta)<=480;', 'const bool finish=grasp&&mag(delta)<=int(grasp_budget::FineAt);')
    p=once(p,'int span=finish?64:(grasp?240:896);','int span=finish?int(grasp_budget::FinePitch):(grasp?int(grasp_budget::Pitch):896);')
    p=once(p,'const uint16_t speedCap=finish?2u:(grasp?5u:12u);','const uint16_t speedCap=finish?grasp_budget::FineRpm:(grasp?grasp_budget::CloseRpm:12u);')
    p=once(p,'if(op==Op::Grasp&&position>=p.map(stat.raw))return Result::Denied;', '''if(op==Op::Grasp){
    const uint16_t current=p.map(stat.raw),dest=p.map(position,true);
    if(current==Unknown||dest==Unknown||position>=current||
       stat.ma>=p.contact_ma||stat.state!=1||mag(stat.rpm)>1)return Result::Denied;
    // Refuse this command before any step. A shorter command always needs a new explicit request.
    if(!grasp_budget::fits(unsigned(mag(int(dest)-int(stat.raw))),p.maxrpm)){
     invalidate();
     return Result::Denied;
    }
   }''')
    new=text(HERE/'grasp_budget.hpp')
    def diff(a,b,n):
        return ''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='a/firmware/'+n if a else '/dev/null',tofile='b/firmware/'+n))
    save(HERE/'controller-review.patch',diff(original,p,name)+diff('',new,'grasp_budget.hpp'))
    save(STAGE/name,p);save(STAGE/'grasp_budget.hpp',new)
    shutil.copyfile(FW/'bcan_wire.hpp',STAGE/'bcan_wire.hpp')
    # Reuse the project's virtual driver and motion model, never a live USB transport.
    sh=text(SIM/'loop_test.cpp')
    sh=once(sh,'#include "../firmware/test/control_test.cpp"','#include "control_test.cpp"')
    sh=once(sh,'x.move(pair[1],kind?Op::Grasp:Op::Move);','''auto before=x.hw.moved;
  auto result=x.a.command(x.now,kind?Op::Grasp:Op::Move,x.tag(),pair[1]);
  if(result!=Result::Accepted){
   T(kind==1 && result==Result::Denied && x.a.state()==Mode::Ready);
   x.run(18);
   T(x.hw.moved==before && x.a.state()==Mode::Ready);
   out<<"grasp,"<<pair[0]/100.<<","<<pair[1]/100.<<","<<tick<<","<<(instant?"instant_speed":"acc2")<<",0,"<<prof.map(x.hw.angle)/100.<<",,0,0,0,PreflightDenied,0\\n";
   continue;
  }''')
    save(STAGE/'replay.cpp',sh)
    save(STAGE/'stress_model.hpp',once(sh,'int main(){','int offline_full_replay(){'))
    shutil.copyfile(FW/'test'/'control_test.cpp',STAGE/'control_test.cpp')
def run(args):
    p=subprocess.run(list(map(str,args)),cwd=STAGE,capture_output=True,text=True,timeout=100,errors='replace')
    if p.returncode: raise RuntimeError(f'process {args[0]} returned {p.returncode}\n{p.stdout[-680:]}\n{p.stderr[-980:]}')
    return p.stdout.strip()
def compile_and_test():
    (STAGE/'results').mkdir(exist_ok=True)
    tests={}
    for stem,fn in [('control','control_test.cpp'),('replay','replay.cpp'),('timing',HERE/'stress.cpp')]:
        exe=STAGE/(stem+'.exe')
        run(['g++','-std=c++17','-O2','-static','-Wall','-Wextra','-Werror','-I.',fn,'-o',exe])
        tests[stem]=run([exe])
        print(stem,tests[stem][-210:],flush=True)
    # Build a relocatable Cortex-M4 translation unit; no binary or HEX is produced.
    arm=Path(os.environ.get('ARM_GPP',Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin/arm-none-eabi-g++.exe'))
    save(STAGE/'compile_guard.cpp','''#include "bcan_controller.hpp"
extern "C" unsigned screen(bcan::Axis& a, unsigned now, uint16_t token, uint16_t gap){
 return unsigned(a.command(now,bcan::Op::Grasp,token,gap));
}
''')
    run([arm,'-std=c++17','-Os','-mcpu=cortex-m4','-mthumb','-mfloat-abi=hard','-mfpu=fpv4-sp-d16','-ffreestanding','-fno-exceptions','-fno-rtti','-Wall','-Wextra','-Werror','-c','compile_guard.cpp','-o','screen.o'])
    tests['ARM']=run([arm,'--version']).splitlines()[0]
    return tests
def audit():
    base=csvrows(SIM/'results/motion.csv')
    new=csvrows(STAGE/'results/motion.csv')
    assert len(base)==len(new)==144
    assert sum(r['fault']=='Timeout' for r in base)==5
    count=collections.Counter(x['fault']for x in new)
    assert set(count)=={'OK','PreflightDenied'}
    for b,a in zip(base,new):
        assert all(a[k]==b[k]for k in ('type','start_mm','end_mm','period_ms','ramp'))
        if b['fault']=='Timeout':assert a['fault']=='PreflightDenied'
        if a['fault']=='OK':assert a==b
        else:assert int(a['executed_steps'])==0
    for key in ('confirmed_segments','faults'):
        assert csvrows(STAGE/'results'/f'{key}.csv')==csvrows(SIM/'results'/f'{key}.csv')
    retests=csvrows(STAGE/'results/confirmed_segments.csv')
    assert len(retests)==48 and sum(x['completed']=='1'for x in retests)==8
    assert sum(x['second_authorized']=='1'for x in retests if x['scenario']!='independent_confirmation')==0
    for k in ('motion','confirmed_segments','faults','stress'):
        shutil.copyfile(STAGE/'results'/f'{k}.csv',HERE/f'{k}.csv')
    stress=csvrows(HERE/'stress.csv')
    assert all(int(row['accepted'])==int(row['completed'])and row['faults']=='0' and row['moved_on_denial']=='0'for row in stress)
    return dict(total=len(new),original_timeout=5,completed=count['OK'],denied_before_motion=count['PreflightDenied'],extra_denials=count['PreflightDenied']-5,
        confirmed_segments=len(retests),fault_comparisons=60,stress={k:sum(int(x[k])for x in stress)for k in ('tested','completed','denied','faults','moved_on_denial')})
def main():
    paths=[FW/'bcan_controller.hpp',FW/'bcan_wire.hpp',SIM/'loop_test.cpp',FW/'test/control_test.cpp',ROOT/'output/firmware/BCAN-REF-observe.bin',ROOT/'output/calibration/28D-blank.json']
    hashes={p.relative_to(ROOT).as_posix():digest(p)for p in paths}
    patch()
    data={'scope':'offline candidate only','firmware_flashed':False,'linked_motion_binary':False,'physical_verification':False,'input_sha256':hashes,'tests':compile_and_test()}
    data.update(audit())
    assert all(digest(p)==hashes[p.relative_to(ROOT).as_posix()]for p in paths)
    data['patch_sha256']=digest(HERE/'controller-review.patch')
    save(HERE/'verification.json',json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    print('baseline',data['completed'],data['denied_before_motion'],'stress',data['stress'])
if __name__=='__main__':main()
