"""Final guard candidate. Uses a separate scratch area. Does not build a flashable binary.
All changes are relative to gripper_v5c_design/firmware. Data-source age is UNMEASURED on real boards.
"""
from regression import *
import retest
def create():
    h=W/'guarded-source';h.mkdir(exist_ok=True)
    folder=D/'guarded';folder.mkdir(exist_ok=True)
    assert sha(D/'contact-review.patch')==json.loads(read(D/'refresh.json'))['patch_sha256']
    for f in ('grasp_budget.hpp','bcan_wire.hpp','replay.cpp','stress_model.hpp','check.cpp'):
        shutil.copyfile(A/f,h/f)
    sr=read(A/'bcan_controller.hpp')
    sr=once(sr,' Knot pts[7]{};', ''' Knot pts[7]{};
 // Largest validated age of fields at receipt, including internal filtering and transmission.
 // Unknown by default. No value inferred from a fast CAN round trip.
 uint16_t sourceAgeMs=0;''')
    sr=once(sr,'drive(c.valid()&&writes)', 'drive(c.valid()&&writes&&c.model_dlc==7&&c.sourceAgeMs>0&&c.sourceAgeMs<=MaxAge)')
    sr=once(sr,'accept=q.value==0x16 && (q.fmt&255)==0x20 &&',
       '''// Six-byte 40H can mean three version bytes without a boot byte. Keep the
    // original bytes for inspection; require explicit firmware AND boot fields.
    accept=q.value==0x16 && q.fmt==0x0720u &&''')
    sr=once(sr,'if(mode==Mode::Touch&&awaitStopScan&&k>=9){',
       '''// Count only poll transactions begun strictly past the tested delay bound.
  // The stop ACK starts the same 1500 ms deadline, including this verification.
  if(mode==Mode::Touch&&awaitStopScan&&k>=9&&uint32_t(txn-contactAt)>p.sourceAgeMs){''')
    write(h/'bcan_controller.hpp',sr)
    def diff(a,b,f):
        return ''.join(difflib.unified_diff(a.splitlines(True),b.splitlines(True),fromfile='a/firmware/'+f if a else '/dev/null',tofile='b/firmware/'+f))
    patch=folder/'contact-review.patch'
    write(patch,diff(read(P/'firmware/bcan_controller.hpp'),sr,'bcan_controller.hpp')+diff('',read(h/'grasp_budget.hpp'),'grasp_budget.hpp'))
    for f in ('control_test.cpp','explicit_regression.cpp'):
        write(h/f,once(read(A/f),'p.model_dlc=7;', 'p.model_dlc=7;p.sourceAgeMs=5; // Covers injected delays of zero to four ms.\n '))
    for f in ('load_faults.cpp','admission.cpp','hold.cpp'):
        src=once(read(D/f),'#include "../firmware/test/control_test.cpp"','#include "control_test.cpp"')
        if f=='hold.cpp':
            src=once(src,'Fixture x;x.arm();x.run(5);','''Fixture x;auto p=profile();p.sourceAgeMs=uint16_t(refresh);x.a=Axis(p,true);
 if(refresh>int(MaxAge)){
  T(!x.a.authorized());x.probe();
  T(x.a.command(x.now,Op::Arm,x.tag(),3300)==Result::Denied);
  x.run(9);T(x.hw.moved==0&&x.hw.wrote==0);
  return {4,-1,-1,x.a.error()};
 }
 x.arm();x.run(5);''')
            src=once(src,'int a[4]={};','int a[5]={};')
            src=once(src,'phases,contact,locked,advanced,unfinished,','phases,contact,locked,advanced,unfinished,age_denied,')
            src=once(src,'<<a[3]<<","<<','<<a[3]<<","<<a[4]<<","<<')
            src=once(src,'T(shown==1);','T(shown==0);')
            src=once(src,'if(refresh==1)T','if(!held)T(a[0]==0);\n  if(refresh==1)T')
            src=once(src,'T(z.fault==Fault::OK&&z.ack>=z.stop+6*tick&&z.stop>=72);',
                'T(z.fault==Fault::OK&&z.ack>z.stop+refresh+5*tick&&z.stop>=72);')
        write(h/f,src)
    return h,folder,sha(patch)
def main():
    h,d,pid=create()
    details={'patch_sha256':pid,'source_candidate_sha256':sha(D/'contact-review.patch'),'profile_source_age_ms':0,'live_hardware':False,'motion_image':False}
    arm=Path(os.getenv('ARM_GPP',Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin/arm-none-eabi-g++.exe'))
    run([arm,'-Os','-Wall','-Werror','-std=c++17','-mcpu=cortex-m4','-mthumb','-mfloat-abi=hard','-mfpu=fpv4-sp-d16','-ffreestanding','-fno-exceptions','-fno-rtti','-c',h/'check.cpp','-o',h/'check.o'])
    details['arm']=run([arm,'--version']).splitlines()[0]+' object only'
    for f,files in [('hold',['hold.csv','empty_control.csv']),('load_faults',['review.csv','review_trace.csv']),('admission',['admission-review.csv']),('explicit_regression',[]),('age_bound',[])]:
        src=h/(f+'.cpp')
        if f=='age_bound':shutil.copyfile(D/'age_bound.cpp',src)
        log=compile_run(src,h,W/('guarded_'+f+'.exe'),[(d if q!='empty_control.csv' else h)/q for q in files])
        details[f]=log;print(f,log,flush=True)
        if f=='admission':
            before=readcsv(D/files[0]);after=readcsv(d/files[0])
            assert len(before)==len(after)==56
            diffs=[(x,y)for x,y in zip(before,after)if x!=y]
            assert len(diffs)==1
            x,y=diffs[0]
            assert x['case']=='109_DLC6_not_commissioned' and x['profile']=='write_locked' and x['status_mask']=='32767'
            assert dict(x,status_mask='32766')==y
            details['ambiguous_40H']='DLC 6 kept as bytes only, no identity validation or write permission'
        if f=='load_faults':
            before=readcsv(D/'review.csv');after=readcsv(d/'review.csv')
            assert len(before)==len(after)==4320
            changes=[]
            for x,y in zip(before,after):
                for k in x:
                    if x[k]==y[k]:continue
                    assert k in ('fault_seen_ms','mock_disable_ms','contact_state_ms') and int(y[k])-int(x[k])==int(x['period_ms']),(k,x,y)
                    changes.append(k)
            details['extra_tick_after_stop']=dict(Counter(changes))
    z=readcsv(d/'hold.csv');pre=readcsv(D/'hold.csv')
    assert len(z)==len(pre)==280
    for x,y in zip(z,pre):
        assert all(x[k]==y[k]for k in ('event','delayed_field','tick_ms','refresh_ms','phases'))
        assert int(x['phases'])==sum(int(x[k])for k in ('contact','locked','advanced','unfinished','age_denied'))
        assert int(x['age_denied'])==(int(x['phases'])if int(x['refresh_ms'])>70 else 0)
    for k in ('sustained','temporary_15ms'):
        sel=[x for x in z if x['event']==k]
        details[k]={key:sum(int(x[key])for x in sel)for key in ('phases','contact','locked','advanced','unfinished','age_denied')}
        details[k]['before_contact']=sum(int(x['contact'])for x in pre if x['event']==k)
        print(k,details[k],flush=True)
    assert details['temporary_15ms']['contact']==0
    write(d/'regression.json',json.dumps(details,ensure_ascii=False,indent=2)+'\n')
    retest.D=d;retest.A=h
    retest.main()
if __name__=='__main__':main()
