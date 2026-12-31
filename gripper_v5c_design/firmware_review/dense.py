"""All integer periods and all integer phases in the 1-70 ms candidate screen.
This is a deterministic grid. Counts are not observed rates or reliability probabilities.
"""
from regression import *
if __name__=='__main__':
    h=W/'guarded-source';d=D/'guarded'
    s=read(h/'hold.cpp')
    s=once(s,'for(int refresh:{1,5,10,20,30,50,80,100,120,150,200,250,500,1000})','for(int refresh=1;refresh<=70;++refresh)')
    s=once(s,'auto z=sample(held,channel,refresh,ph,tick);','auto z=sample(held,channel,refresh,ph,tick,(held&&channel==0&&tick==5&&refresh==70&&ph==0)?&log:nullptr);')
    write(h/'dense_hold.cpp',s)
    q=d/'dense.csv'
    result=compile_run(h/'dense_hold.cpp',h,W/'dense_check.exe',[q,d/'example_age70.csv'])
    z=readcsv(q)
    assert len(z)==1400
    data={'scope':'one physical signal model, no real hardware, no lab or force claims','compiled':result,'patch_sha256':sha(d/'contact-review.patch')}
    print(result,flush=True)
    for event in ('sustained','temporary_15ms'):
        cut=[r for r in z if r['event']==event]
        vals={k:sum(int(x[k])for x in cut)for k in ('phases','contact','locked','advanced','unfinished','age_denied')}
        assert vals['age_denied']==vals['unfinished']==0 and vals['phases']==24850
        if event=='sustained':
            assert vals['advanced']==0
            vals['min_stop_ms_on_detection']=min(int(x['min_stop_delay_ms'])for x in cut if int(x['contact']))
            vals['max_stop_ms_on_detection']=max(int(x['max_stop_delay_ms'])for x in cut if int(x['contact']))
            vals['max_contact_ms_on_detection']=max(int(x['max_contact_delay_ms'])for x in cut if int(x['contact']))
            vals['all_fields_5ms']={k:sum(int(x[k])for x in cut if x['tick_ms']=='5'and x['delayed_field']=='all')for k in ('phases','contact','locked')}
        else:assert vals['contact']==0
        data[event]=vals
        print(event,vals,flush=True)
    write(d/'dense.json',json.dumps(data,indent=2)+'\n')
