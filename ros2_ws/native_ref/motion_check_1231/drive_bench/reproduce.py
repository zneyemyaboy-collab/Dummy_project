"""Re-run isolated model tests from local inputs. No interface to a board or physical bus."""
import os
import subprocess
import sys
from pathlib import Path
import argparse
from logic_lab import HERE,WORK,OUT,LAB,RUN,need,read,save,digest

def isolated(script, *args, limit=840):
    result=subprocess.run([sys.executable,'-B','-X','utf8','-u',str(HERE/script),*args],
          cwd=HERE,timeout=limit,stdin=subprocess.DEVNULL,capture_output=True)
    raw=result.stdout+result.stderr
    (WORK/(script+('-veto' if args else '')+'.txt')).write_bytes(raw)
    if result.returncode:
        print(raw.decode('utf8','replace')[-1600:]);result.check_returncode()
    return raw.decode('utf8','replace').strip()

def basic_checks():
    import logic_lab
    return logic_lab.check_sources()

def observer():
    import logic_lab
    results={}
    for opt in ('-O2','-Ofast'):
        exe=WORK/('safety_observer'+opt+'.exe')
        subprocess.run([os.environ.get('HOST_CXX','g++'),'-std=c++17','-DCPU_FIXTURE_ONLY=1',
            '-Wall','-Wextra','-static',opt,str(HERE/'monitor_test.cpp'),'-o',str(exe)],
            check=True,stdin=subprocess.DEVNULL,cwd=WORK,timeout=120)
        results[opt]=logic_lab.run([exe]).strip()
        need('10070 checks' in results[opt],'supervisor checks incomplete')
    save(OUT/'monitor_checks.json',results)
    return results

def parser_checks():
    logs=[]
    for name in ('test_record_check.py','test_inbox.py'):
        logs.append(isolated(name))
    ((OUT if RUN else WORK)/'file_tests.txt').write_text('\n\n'.join(logs)+'\n',encoding='utf8')
    return logs

def full():
    import shutil
    from datetime import datetime
    if not RUN:
        env=os.environ.copy()
        env['REF_BENCH_SCRATCH_ID']=datetime.now().strftime('%Y%m%dT%H%M%S_%f')
        subprocess.run([sys.executable,'-B','-X','utf8','-u',str(HERE/'reproduce.py'),'rebuild'],
                       cwd=HERE,env=env,stdin=subprocess.DEVNULL,timeout=3600,check=True)
        return
    WORK.mkdir(exist_ok=False,parents=True)
    OUT.mkdir()
    print('Isolated run',RUN,flush=True)
    for name in ('devices.json','ref_20261231_024816_298670.json'):
        p=HERE/'results'/name
        shutil.copy2(p,OUT/name)
        need(digest(p)==digest(OUT/name),'input byte mismatch')
    
    basic_checks()
    import logic_lab,witness,assess,audit
    print('Rebuild the two no-I/O Cortex-M3 models',flush=True)
    observer()
    import extra_tests
    extra_tests.tests()
    logic_lab.matrix()
    logic_lab.drive_sweeps()
    witness.compile_image()
    print('Running isolated, processor-only feedback trials',flush=True)
    print(isolated('cpu_link.py',limit=1200))
    print(isolated('cpu_link.py','--with-veto',limit=1200))
    print(isolated('test_veto_image.py',limit=650))
    parser_checks()
    assess.summarize()
    audit.audit(True)
    summary=read(OUT/'summary.json')
    saved=read(HERE/'results/summary.json')
    for key in ('models','history','physical','paired'):
        need(summary[key]==saved[key],'stored outcome differs: '+key)
    for name in ('coupled.json','coupled_veto.json'):
        need(read(OUT/name)['cases']==read(HERE/'results'/name)['cases'],'per-tick mismatch: '+name)
    save(WORK/'replay_ok.json',dict(compared_to_archived=True,run_id=RUN,paired_trajectories=14,
                      physical_inputs_copied=True,board_access=False,lab_release=False))
    print('Model checks finished. Release is always false. Compare the saved archive separately.')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('action',nargs='?',choices=('audit','rebuild','log-tests'),default='audit')
    opt=p.parse_args()
    if opt.action=='rebuild':full()
    elif opt.action=='log-tests':
        WORK.mkdir(exist_ok=True,parents=True)
        print(*parser_checks(),sep='\n')
    else:
        import audit
        audit.audit()
