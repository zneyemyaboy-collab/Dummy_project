"""Conduct an internal sample-and-hold sweep against the uninstalled review patch."""
from regression import *
if __name__=='__main__':
    q=D/'hold.csv'
    log=D/'hold_example.csv'
    data=compile_run(D/'hold.cpp',A,W/'hold.exe',[q,log])
    print(data)
    rows=readcsv(q)
    assert len(rows)==280 and all(sum(int(x[c])for c in ('contact','locked','advanced','unfinished'))==int(x['phases']) for x in rows)
    what={'model':'illustrative, no measured refresh rates or force','log':data,'patch_sha256':sha(D/'contact-review.patch'),
      'phases':sum(int(x['phases'])for x in rows),'rows':len(rows),'sample_ms':72,'release_ms':87}
    for ev in ['sustained','temporary_15ms']:
        for col in ['all','current','speed','position','run_state']:
            print(ev,col,[(x['refresh_ms'],x['contact'],x['max_stop_delay_ms'])for x in rows if x['event']==ev and x['delayed_field']==col and x['tick_ms']=='5' and int(x['refresh_ms']) in (1,30,80,100,150,500,1000)])
    write(D/'refresh.json',json.dumps(what,indent=2)+'\n')
