"""Additional convergence proof, deterministic boundaries and real-log replay on the inhibited build only."""
from logic_lab import OUT,WORK,LAB,HERE,ROOT,read,save,digest,need
from witness import select
import sys,os,subprocess,itertools
sys.path.insert(0,str(LAB))
import arm_integration as a4
from arm_replay import REST,Q


def experiment(cpu,start,freeze=-1,hold_early=False,drop=-1):
    t=cpu.warm(start)
    if t[8]!=1:return dict(result='preflight',reason=t[9])
    q=list(start)
    stable=None
    for k in range(1010):
        t=cpu.step(345000+k*5000,q,k%8==0,flags=126,omit=drop if k>=90 else -1)
        if t[8]==6:return dict(result='latched',reason=t[9],elapsed=t[3],failed_axis=freeze+1)
        if t[14]:
            if stable is None: stable=t[3]
            if not hold_early:return dict(result='hold',elapsed=t[3])
            q[3]=.0245  # below the 0.03 drift guard but above the evidence threshold
        else:
            q=list(t[16:22])
            if freeze>=0:q[freeze]=start[freeze]
    return dict(result='expired',elapsed=t[3],stable=stable,still_holding=bool(t[14]))


def main():
    archive=read(LAB/'firmware_audit.json')
    a4.WORK=WORK
    cpu=a4.Integration()
    initial=[.08,-77.6841,182.8097,.0325,.0338,.1898]
    old,after=[],[]
    for axis in range(6):
        old.append(experiment(cpu,initial,axis))
    formerly_held=experiment(cpu,initial,hold_early=True)
    need(formerly_held['result']=='expired' and formerly_held['still_holding'],'the old version should remain in hold for this control stimulus')
    candidate=select()
    cpu=a4.Integration()
    for axis in range(6):
        after.append(experiment(cpu,initial,axis))
    need(all(v['result']=='latched' and v['reason']==19 for v in after),'motion evidence failure')
    need(all(old[j]['result']=='hold' for j in (0,3,4)),'prior behavior changed')
    need(all(old[j]['result']=='latched' for j in (1,2,5)),'existing stalls not retained')
    returned=experiment(cpu,initial,hold_early=True)
    need(returned['result']=='latched' and returned['reason']==23,'hold must be monitored')
    for j in range(6):
        r=experiment(cpu,initial,drop=j)
        need(r['result']=='latched' and r['reason']==5,'loss missed')
    timestamps=[]
    corners=[(-.099,.099),(-78.199,-74.951),(179.951,183.099),(-.149,.149),(-.149,.149),(-.499,.499)]
    for p in itertools.product(*corners):
        r=experiment(cpu,list(p))
        need(r['result']=='hold' and r['elapsed']<24000000,'qualified corner rejected')
        timestamps.append(r['elapsed'])
    # Previous motion samples, replayed only as synthetic stationary initial conditions.
    rejected=0
    for f in (HERE.parent/'pose/measurement_20261231_010417_318688.json',HERE.parent/'startup/last_read.json'):
        for row in read(f)['rows']:
            t=cpu.warm(row['q'])
            need(t[8]==0 and t[9]==12 and not t[12],'outside pose wrongly admitted')
            rejected+=1
    need(rejected==140,'historical sample count')
    data=dict(ref_original=archive['bin_sha256'],inhibited_test_variant=candidate['sha256'],
              synthetic_start=initial,original_frozen_by_axis=old,with_veto_frozen_by_axis=after,
              old_holds_after_loss=formerly_held,hold_loss=returned,missing_by_axis=6,accepted_corners=len(timestamps),time_range_us=[min(timestamps),max(timestamps)],
              rejected_historical=rejected,hardware_release=False,
              sensitivity='A requested move below three nominal encoder counts is too small for this motion test; standard checks still apply.')
    save(OUT/'veto_checks.json',data)
    print('before',[(r['result'],r.get('reason')) for r in old])
    print('after',[(r['result'],r.get('reason')) for r in after])
    print('dynamic synthetic corner cases',len(timestamps),'historical refused',rejected)
if __name__=='__main__':main()
