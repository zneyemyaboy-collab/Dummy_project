"""Verify the source evidence, distributions, immutable deliverables and fail-closed gates."""
from regression import *
import itertools
g=D/'guarded'
z=lambda f:json.loads(read(f))
def table(q):return readcsv(q)
def integrity(parent,listing):
    total=0;rows=table(parent/listing);bad=[]
    for r in rows:
        key=r.get('相对路径',r.get('文件'))
        f=parent/key
        if not f.is_file() or f.stat().st_size!=int(r['字节']) or sha(f).lower()!=r['SHA256'].lower():bad.append(key)
        else:total+=1
    return {'checked':len(rows),'matched':total,'mismatch':bad}
def validate():
    a=z(D/'rebuild.json')
    assert a['matches_previously_built_byte_for_byte']and a['image']['arm_writes_blocked'] and a['image']['gripper_writes_blocked']
    for f,h in {**a['initial'],**a['application_sha256']}.items():assert sha(P/f)==h,f
    assert z(D/'evidence.json')['vendor_files_verified']==len(table(D/'manifest.csv'))==23
    patch=sha(g/'contact-review.patch')
    assert patch==z(g/'regression.json')['patch_sha256']==z(g/'dense.json')['patch_sha256']==z(g/'retest.json')['hash']
    oldsha=sha(D/'contact-review.patch')
    assert z(g/'regression.json')['source_candidate_sha256']==z(D/'regression.json')['patch_sha256']==z(D/'refresh.json')['patch_sha256']==oldsha
    for f in [g/'contact-review.patch',D/'contact-review.patch']:
        assert not run(['git','-C',P,'apply','--check',f])
    m={'scope':'host-side simulation only','observed_image_sha256':a['image']['sha256'],'approved_for_motion':False,'review_sha256':patch}
    m['stock_files']=integrity(P/'output','文件核对表.csv')
    m['standard_shaft']=integrity(P/'standard_shaft/output','核对表.csv')
    for k in ('stock_files','standard_shaft'):print(k,m[k],flush=True)
    assert not any(any(D.rglob('*.'+s))for s in ('bin','exe','hex','elf','zip','rar'))
    pretty=['稳定受阻','转速回报冻结为零且位置在动','高速移动且电流偏高','没有进展且电流正常','受阻但转速冻结在高值',
       '已有位移后各路读数同时冻结','正常完成首个小步','首步发出后无位移而电流偏高','孤立的电流尖峰','过流回报','堵转标记','电压越界',
       '电压电流回包丢失','位置回包丢失','总线失联','运行状态异常','启动前电流已升高','缓慢移动且电流偏高','不支持电流回读','移动后静止且电流正常',
       '停车后位置仍变','停车后转速仍高','停车后状态仍是运动','停车后位置回包丢失','停车后电流回落','停车后过流','停车后堵转','停车后意外失能','停车后总线失联','停车完成应答且后续正常']
    labels={'locked':'故障锁定','candidate':'接触候选','advanced':'发出下一步','bus_off_unconfirmed':'总线中断，未确认失能'}
    base,rev=[table(q)for q in [D/'baseline.csv',g/'review.csv']]
    keys=list(dict.fromkeys(x['case']for x in base));assert len(base)==len(rev)==4320 and len(keys)==len(pretty)
    def sel(data,k):return [r for r in data if r['case']==k]
    def fmt(data):return ' / '.join(f'{labels[k]} {v}'for k,v in Counter(x['result']for x in data).items())
    n=[];cases={}
    for name,cn in zip(keys,pretty):
        b,r=sel(base,name),sel(rev,name)
        for batch in (b,r):
            assert len(batch)==144
            assert {tuple(int(t[v])for v in ('direction','period_ms','lag_ms','phase')) for t in batch}==set(itertools.product((1,-1),(5,6,8,10),(0,2,4),range(6)))
        before=sum(int(x['steps'])>0 for x in b);after=sum(int(x['steps'])>0 for x in r)
        n.append([name,cn,len(r),fmt(b),fmt(r),before,after,' / '.join(f'{k} {v}'for k,v in Counter(x['fault']for x in r).items())])
        cases[name]={'old':fmt(b),'candidate':fmt(r),'old_motion':before,'new_motion':after}
    with (D/'场景对照.csv').open('w',encoding='utf-8-sig',newline='')as f:
        w=csv.writer(f);w.writerow(['场景号','注入情况','组合数','原控制逻辑','带读数延迟限制的候选','原逻辑起步组数','新逻辑起步组数','候选状态码']);w.writerows(n)
    assert {k for k in keys if any(x['result']=='candidate' for x in sel(rev,k))}=={'true_contact','fully_frozen_after_progress','ack_completed'}
    for i in [1,7,16,17]+list(range(20,29)):
        assert all(x['result']=='candidate' for x in sel(base,keys[i]))
        assert all(x['result']in('locked','bus_off_unconfirmed')for x in sel(rev,keys[i]))
    assert cases[keys[16]]['old_motion']==120 and cases[keys[16]]['new_motion']==0
    for key in ('true_contact','ack_completed','fully_frozen_after_progress'):
        assert all(int(x['contact_state_ms'])>=int(x['stop_sent_ms'])+int(x['lag_ms'])+6*int(x['period_ms'])for x in sel(rev,key))
    def strip(rows):return [{k:v for k,v in x.items()if k!='case'}for x in rows]
    for data in (base,rev,table(D/'baseline_trace.csv'),table(g/'review_trace.csv')):
        assert strip(sel(data,keys[0]))==strip(sel(data,keys[5]))
    for q in [D/'admission-base.csv',g/'admission-review.csv']:
        assert len(table(q))==56 and not any(int(x['writes_during_probe']) for x in table(q))
        assert all(x['virtual_arm_request_accepted']==x['expected']for x in table(q))
        assert not any(int(x['virtual_arm_request_accepted']) for x in table(q)if x['profile']=='write_locked')
    m['load']={'scenarios':len(keys),'replays_per_version':len(rev),'rows_per_type':144,'misleading_incoming_proxies':4*144,
         'post_stop_faults':9*144,'late_current_moves_before':120,'late_current_moves_after':0,'frozen_false_contact':144,
         'twin_observations_equal_in_model':True}
    m['timing_ms']={}
    for dt in (5,6,8,10):
        values={}
        for k,arr in [('original',base),('candidate',rev)]:
            cut=[x for x in sel(arr,'true_contact') if int(x['period_ms'])==dt]
            times=[int(x['stop_sent_ms'])-int(x['move_start_ms'])-36 for x in cut]
            assert min(times)==max(times)
            values[k]=times[0]
            if k=='candidate':
                t=[int(x['contact_state_ms'])-int(x['move_start_ms'])-36 for x in cut]
                values['post_scan_range']=[min(t),max(t)]
        m['timing_ms'][dt]=values
    m['dense']=z(g/'dense.json')
    m['motion']=z(g/'retest.json')
    m['gates']=z(g/'regression.json')
    assert m['motion']['stress']['tested']==9744 and m['gates']['temporary_15ms']['before_contact']==104
    assert m['dense']['temporary_15ms']['contact']==0 and m['dense']['sustained']['advanced']==0
    assert not any(m[k]['mismatch']for k in ('stock_files','standard_shaft'))
    write(D/'validations.json',json.dumps(m,ensure_ascii=False,indent=2)+'\n')
    print(m['load'],m['timing_ms'])
if __name__=='__main__':validate()
