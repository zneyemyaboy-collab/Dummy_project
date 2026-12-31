"""Rerun existing time-domain and stress sweeps against staged candidate. Offline only."""
from regression import *
def main():
    b=P/'commissioning'
    d=D/'replay';d.mkdir(exist_ok=True)
    wr=W/'results';wr.mkdir(exist_ok=True)
    assert sha(D/'contact-review.patch')==json.loads(read(D/'regression.json'))['patch_sha256']
    # The original faults fixture injects high current before first closure and checks Contact.
    # Retain the injection, require a pre-motion rejection, and keep all other faults unchanged.
    mod=read(A/'replay.cpp')
    updated=once(mod,'else if(kind==8)T(x.a.state()==Mode::Contact);',
                 'else if(kind==8)T(x.a.error()==Fault::Unexpected && off>0 && x.hw.moved==0);')
    write(A/'new_replay.cpp',updated)
    write(d/'expectation.diff',''.join(difflib.unified_diff(mod.splitlines(True),updated.splitlines(True),fromfile='prior/replay.cpp',tofile='offline/new_replay.cpp')))
    a=compile_run(A/'new_replay.cpp',A,W/'new_replay.exe',[])
    print(a,flush=True)
    tm=compile_run(b/'stress.cpp',A,W/'new_stress.exe',[])
    print(tm,flush=True)
    report={'scope':'offline, no motor connection or firmware download','hash':sha(D/'contact-review.patch'),'model':a,'estimate':tm}
    for f in ['stress','motion','confirmed_segments','faults']:
        old=readcsv(b/(f+'.csv'))
        data=readcsv(wr/(f+'.csv'))
        assert len(old)==len(data)>0
        shutil.copyfile(wr/(f+'.csv'),d/(f+'.csv'))
        if f=='stress':
            stats={k:sum(int(x[k])for x in data)for k in ('tested','accepted','completed','denied','faults','moved_on_denial')}
            stats['max_ms']=max(int(x['longest_elapsed_ms'])for x in data)
            print(stats,flush=True)
            assert stats['tested']==9744 and stats['accepted']==stats['completed'] and stats['faults']==stats['moved_on_denial']==0 and stats['max_ms']<=14000
            report['stress']=stats
        if f=='motion':
            assert len(data)==144 and Counter(x['fault']for x in data)=={'OK':136,'PreflightDenied':8}
            for x,y in zip(data,old):
                assert all(x[k]==y[k] for k in ('type','start_mm','end_mm','period_ms','ramp','fault','completed','executed_steps','goal_gap_mm'))
                if x['fault']!='OK':assert int(x['executed_steps'])==0
            report['motion']=dict(samples=len(data),completed=136,denied=8,extra_ms_max=max(int(x['elapsed_ms'])-int(y['elapsed_ms'])for x,y in zip(data,old)),
              max_abs_error_mm=max(abs(float(x['error_mm']))for x in data if x['completed']=='1'),max_interval_ms=max(int(x['max_power_query_interval_ms'])for x in data))
        if f=='confirmed_segments':
            assert len(data)==48 and all((x['completed']==x['second_authorized']=='1') if x['scenario']=='independent_confirmation' else (x['completed']==x['second_authorized']=='0')for x in data)
            t=[int(x['first_ms'])+int(x['second_ms'])for x in data if x['completed']=='1']
            report['segmented']=dict(authorized=8,blocked=40,range_ms_excludes_operator=[min(t),max(t)],
                first_contact=Counter(x['fault']for x in data if x['scenario']=='first_contact'))
        if f=='faults':
            assert len(data)==60
            assert all(x==y for x,y in zip(data,old)if x['case']!='contact')
            assert all(x['off']=='1'and x['fault']=='Unexpected'for x in data if x['case']=='contact')
            report['faults']={'samples':60,'unchanged':54,'updated_pre_motion_high_current':6}
    write(D/'retest.json',json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(report['motion'],report['segmented'])
if __name__=='__main__':main()
