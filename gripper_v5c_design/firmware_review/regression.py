"""Offline rerun of legacy cases, decision gates and changed contact expectations. Never flashes."""
from compare import *
from collections import Counter
import csv
def readcsv(q):
    with q.open('r',encoding='utf-8-sig',newline='')as f:return list(csv.DictReader(f))
def compile_run(source,header,output,args):
    run(['g++','-std=c++17','-static','-O2','-Wall','-Wextra','-Werror','-I'+str(header),source,'-o',output])
    return run([output]+args)
def main():
    q={'active_firmware_changed':False,'no_device_io':True}
    for name,folder in [('baseline',P/'firmware'),('review',A)]:
        out=D/('admission-'+('base' if name=='baseline' else 'review')+'.csv')
        log=compile_run(D/'admission.cpp',folder,W/('admission-'+name+'.exe'),[out])
        print(name,log,flush=True)
        z=readcsv(out)
        assert len(z)==56 and all(v['virtual_arm_request_accepted']==v['expected']for v in z)
        assert not any(int(v['writes_during_probe'])for v in z)
        assert not any(int(v['virtual_arm_request_accepted'])for v in z if v['profile']=='write_locked')
        q[name]={'admission':log,'accepted_for_test_only':[v['case']for v in z if v['virtual_arm_request_accepted']=='1']}
    original=read(P/'firmware/test/control_test.cpp')
    old=' {Fixture a;a.arm();a.move(2000,Op::Grasp);a.hw.ma=380;a.run(360);T(a.a.error()==Fault::ContactTime&&!a.hw.on);}'
    # The old test presents high feedback BEFORE any close command reaches the drive.
    # Preserve the legacy outcome as a recorded difference; add a real-motion fixture for the hold timeout.
    rep=''' {Fixture a;a.arm();a.move(2000,Op::Grasp);a.hw.ma=380;a.run(360);
    T(a.a.error()==Fault::Unexpected&&!a.hw.on&&a.hw.moved==0);}
 {Fixture a;a.arm();a.move(2000,Op::Grasp);
    for(int i=0;i<12&&a.hw.moved==0;i++)a.run(1);
    T(a.hw.moved==1);
    a.hw.ma=380;a.run(24);T(a.a.state()==Mode::Contact&&a.hw.stopped==1);
    a.run(360);T(a.a.error()==Fault::ContactTime&&!a.hw.on);}'''
    adapted=once(original,old,rep)
    # Retain the first post-motion positive test, but start the high current only after
    # the new asynchronous precheck and the first relative move in either orientation.
    adapted=once(adapted,'a.move(1200,Op::Grasp);a.run(6);a.hw.ma=386;a.run(30);',
        'int movedBefore=a.hw.moved;a.move(1200,Op::Grasp);for(int i=0;i<14&&a.hw.moved==movedBefore;++i)a.run(1);T(a.hw.moved>movedBefore);a.hw.ma=386;a.run(30);')
    write(A/'explicit_regression.cpp',adapted)
    write(D/'regression-expectations.diff',''.join(difflib.unified_diff(original.splitlines(True),adapted.splitlines(True),fromfile='unchanged/firmware/test/control_test.cpp',tofile='offline/explicit_regression.cpp')))
    q['legacy_difference']={'case':'old control_test.cpp:150, high current without prior approach','legacy':'ContactTime','review':'Unexpected; no initial movement; mock motor disabled','modified_original':False}
    q['timing_difference']='Test near line 130 now waits for actual first relative step before injecting post-motion load, not a fixed six ticks.'
    q['explicit_contract']=compile_run(A/'explicit_regression.cpp',A,W/'contract.exe',[])
    print('new expectation and post-motion hold',q['explicit_contract'],flush=True)
    q['patch_sha256']=sha(D/'contact-review.patch')
    (D/'regression.json').write_text(json.dumps(q,ensure_ascii=False,indent=2),'utf8')
if __name__=='__main__':main()
