"""Independent DC balances, state-space cycle maps and thresholds. SI units unless specified."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
from pathlib import Path
import json,math
import numpy as np
from scipy.linalg import expm
from make_models import bus,bridge,buck,RESULTS
def bus_dc(v,arm,load):
    rs=v['Rcom']+v['Rtail']+v['Rf']+v['Rd']
    div=v['R21']+v['R22']
    vm=(v['Vs']-v['Rcom']*arm-v['Vf']-rs*load)/(1+rs/div)
    i=load+vm/div
    assert 0<vm<v['Vbreak'] and i>=0
    return np.array([i+arm,i,vm+v['Vf']+(v['Rf']+v['Rd'])*i,vm,vm*v['R22']/div])
def initial_bus(v):
    _,i,_,vm,s=bus_dc(v,v['Iarm0'],v['Iload0'])
    return dict(Is0=float(i),Vinit=float(vm),Vsense0=float(s))
def linear_link(v,arm,load,dt,x):
    # Linear state transition with D1 conducting and TVS open. Row 3 is an affine constant.
    a=v['R21']; b=v['R22'];e=v['Resr'];l=v['Lline']
    def eq(z):
        i,vc,pa,k=z
        u=(vc+e*(i-load*k+pa/a))/(1+e/a)
        return [((v['Vs']-v['Vf']-v['Rcom']*arm)*k-(v['Rcom']+v['Rtail']+v['Rf']+v['Rd'])*i-u)/l,
          (i-load*k-(u-pa)/a)/v['Cvm'],((u-pa)/a-pa/b)/v['Csense'],0]
    A=np.stack([eq(q)for q in np.eye(4)],axis=1)
    return (expm(dt*A)@np.append(x,1))[:3]
def buck_exact(v):
    # x = [i_L, v_C, 1]. A periodic synchronous fixed-duty CCM solution with affine load.
    P=1/v['F'];d=v['D'];r=v['Ron']+v['RL'];e=v['ESR'];L=v['L1'];C=v['Cap'];io=v['Ibase']
    def mat(vs,dt):
        return expm(np.array([[-(r+e)/L,-1/L,(vs+e*io)/L],[1/C,0,-io/C],[0,0,0]])*dt)
    on=mat(v['Vs'],d*P);off=mat(0,(1-d)*P)
    M=off@on
    x=np.r_[np.linalg.solve(np.eye(2)-M[:2,:2],M[:2,2]),1]
    peak=on@x
    assert np.max(abs(M@x-x))<1e-8
    wave=np.array([mat(v['Vs'],q)@x for q in np.linspace(0,P*d,81)]+[mat(0,q)@peak for q in np.linspace(0,P*(1-d),81)])
    return dict(Iinit=float(x[0]),Vinit=float(x[1]),V5_avg=v['Vs']*d-io*r,
       IL_pp=float(peak[0]-x[0]),V5_pp=float(np.ptp(wave[:,1]+e*(wave[:,0]-io))),IL_max=float(peak[0]))
def pwm_ref(v):
    # Standstill slow-decay bridge, nominal high duty, low-side sense valid during return current.
    d=v['D'];p=1/v['F'];dt=v['Dead'];assert d*p+2*dt<p
    rL=v['Rcoil']+2*v['Ron']+v['Rs']
    rH=rL-v['Rs']*v['Pos']
    l=v['Lcoil']
    a=math.exp(-rH*d*p/l);b=math.exp(-rL*(1-d)*p/l)
    i1=(1-a)*v['Vs']/rH/(1-a*b); i0=i1*b
    avg=(v['Vs']/rH*d*p+(i0-v['Vs']/rH)*l/rH*(1-a)+i1*l/rL*(1-b))/p
    return dict(i_min=i0,i_max=i1,i_mean=avg,i_pp=i1-i0)
def reference():
    items={}
    for vs in (12,18,24):
        v=bus().params|dict(Vs=vs)
        before=bus_dc(v,v['Iarm0'],v['Iload0'])
        step=bus_dc(v,v['Iarm1'],v['Iload1'])
        assert before[2]>step[2] and before[1]<step[1]
        transition=linear_link(v,v['Iarm1'],v['Iload1'],.010,before[[1,3,4]])
        assert np.max(np.abs(transition-step[[1,3,4]]))<0.0001
        items[str(vs)]={'before':before.tolist(),'step_dc':step.tolist()}
    v=bridge().params
    sweep=[pwm_ref(v|{'D':d})for d in (.10,.2,.3)]
    assert all(x['i_mean']<y['i_mean']for x,y in zip(sweep,sweep[1:]))
    items['phase_duty_10_20_30pct']=sweep
    items['buck_0p25A']=buck_exact(buck().params)
    items['PA3_tau_s']=15400*1000/16400*1.1e-6
    items['cutoff_Hz']=1/(2*math.pi*items['PA3_tau_s'])
    (RESULTS/'independent.json').write_text(json.dumps(items,indent=2),'utf8')
    return items
if __name__=='__main__':
    a=reference();print('Expected 18 V common-load step',a['18']);print('Expected PWM',a['phase_duty_10_20_30pct'][1]);print('Expected buck',a['buck_0p25A'])
