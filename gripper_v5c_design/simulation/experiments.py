"""Batch-run PLECS electrical fixtures and compare to independent solutions (no device access)."""
import os
os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='1'
from reference import *
from plecs_runner import Bench
from make_models import ROOT,RESULTS
from pathlib import Path
import time,csv,hashlib
from datetime import datetime,timezone
WAVE=RESULTS/'traces';WAVE.mkdir(exist_ok=True)
def savecsv(name,rows):
    with (RESULTS/name).open('w',encoding='utf-8-sig',newline='')as f:
        wr=csv.DictWriter(f,list(rows[0]));wr.writeheader();wr.writerows(rows)
def stats(t,y,left,right):
    # Keep the event duplicates in PLECS. Zero-width steps should not affect mean/RMS.
    mask=(t>left)&(t<right)
    tt=np.r_[left,t[mask],right];z=np.r_[np.interp(left,t,y),y[mask],np.interp(right,t,y)]
    avg=np.sum(np.diff(tt)*(z[1:]+z[:-1])*.5)/(right-left)
    rms=np.sqrt(np.sum(np.diff(tt)*(z[1:]**2+z[:-1]*z[1:]+z[:-1]**2)/3)/(right-left))
    return [float(avg),float(z.min()),float(z.max()),float(z.max()-z.min()),float(rms)]
class Trial:
    def __init__(self,rpc):
        self.rpc=rpc;self.meta=[];self.bus=[];self.leg=[];self.buck=[];self.errors=[]
    def solve(self,model,key,var,span,dt,samples):
        start=time.monotonic();t,a=self.rpc.sim(model,var,span,dt)
        name=key+'.csv'
        np.savetxt(WAVE/name,np.vstack([t,a]).T,delimiter=',',fmt='%.11g',header='time_s,'+','.join(model.channels),comments='')
        rec={'id':key,'model':model.name,'sha256':hashlib.sha256((ROOT/(model.name+'.plecs')).read_bytes()).hexdigest(),
        'channels':model.channels,'model_vars':var,'max_step_s':dt,'span_s':span,'points':len(t),'xmlrpc_seconds':round(time.monotonic()-start,4),
        'samples':[{ 't':ti, 'values':[float(np.interp(ti,t,y))for y in a]}for ti in samples],
        'final':a[:,-1].tolist(),'file':'traces/'+name}
        self.meta.append(rec)
        print('RUN',key,len(t),np.round(a[:,-1],5),flush=True)
        return t,a
    def link(self,key,edits,dt=1e-6,span=.007,cold=False):
        m=bus();v=m.params|edits
        v.update(dict(Is0=0,Vinit=0,Vsense0=0) if cold else initial_bus(v))
        f=v['Tstart'];g=f+v['Tpulse']
        t,a=self.solve(m,key,v,span,dt,[0,f*.75,f+min(50e-6,v['Tpulse']*.5),g-1e-8,span])
        ib,i,u,w,s=a;adc=s*(v['R21']+v['R22'])/v['R22']
        active=(t>=f)&(t<=g);target=bus_dc(v,v['Iarm0'],v['Iload0'])
        final_err=np.max(np.abs(a[:4,-1]-target[:4]))
        ic=np.clip((w-v['Vbreak'])/v['Rtv'],0,np.inf)
        power=ic*w;etvs=np.sum(np.diff(t)*(power[1:]+power[:-1])/2)
        di=stats(t,i,0,span);b=stats(t,ib,0,span)
        dc_error=rc_error=None
        if not cold and v['Iload1']>0 and float(np.min(i))>1e-6 and not np.any(ic):
            ss=bus_dc(v,v['Iarm1'],v['Iload1'])
            end=np.array([np.interp(g-1e-7,t,y)for y in a])
            dc_error=float(max(abs(end[:4]-ss[:4])))
            expected=linear_link(v,v['Iarm1'],v['Iload1'],v['Tpulse']-1e-7,target[[1,3,4]])
            rc_error=float(abs(expected[2]-end[4]))
            self.errors.append((key,'lin_PA3_V',rc_error,1e-4))
            if v['Tpulse']>=.0015:self.errors.append((key,'DC_V_A',dc_error,1e-3))
        # J1 operating limits concern energized intervals, not the cold voltage ramp.
        idx=t>=.0015 if cold else t>=0
        check=(float(u[idx].min())>=12-1.e-5 and float(u[idx].max())<=24+1.e-5)
        d=dict(case=key,Vs_V=v['Vs'],Iarm_peak_A=max(v['Iarm0'],v['Iarm1']),Iload_step_A=v['Iload1'],
          Rboth_ohm=v['Rcom']+v['Rtail'],Cvm_uF=v['Cvm']*1e6,step_ms=v['Tpulse']*1e3,
          J1_min_V=u[idx].min(),J1_max_V=u[idx].max(),J1_raw_min_V=u.min(),J1_raw_max_V=u.max(),
          VM_min_V=w[idx].min(),VM_max_V=w.max(),PA3_reconstructed_max_V=adc.max(),
          source_peak_A=b[2],arm_trunk_peak_A=max(v["Iarm0"],v["Iarm1"]) if key=="dedicated_pair" else b[2],tail_peak_A=di[2],tail_rms_A=di[4],
          I2t_mA2s=di[4]**2*span*1000,D1_avg_loss_W=di[0]*v['Vf']+v['Rd']*di[4]**2,
          VMevent_end_V=np.interp(g-1.e-8,t,w),ADCevent_end_V=np.interp(g-1.e-8,t,adc),
          Max_filter_lag_V=np.max(np.abs(w[idx]-adc[idx])),TVS_peak_A=ic.max(),TVS_mJ=etvs*1e3,
          J1_in_window=bool(check),above_3A_screen=bool((max(v["Iarm0"],v["Iarm1"]) if key=="dedicated_pair" else b[2])>3.0),cold=cold,dc_error=dc_error,filter_error_V=rc_error,
          V0_VM=w[0],VM_rise_from_pre_V=w.max()-w[0],ADC_rise_from_pre_V=adc.max()-adc[0])
        self.bus.append(d)
        if not cold and v['Iload1']>=0:self.errors.append((key,'end_DC_V_A',float(final_err),.001))
        return d
    def phase(self,key,vm=17.3,goal=.6,pos=1,L=.004,R=5.6,F=20000,D=None,fine=1,ron=.03):
        m=bridge();v=m.params|dict(Vs=vm,Rcoil=R,Lcoil=L,F=F,Pos=pos,Ron=ron)
        v['D']=D if D is not None else (R+2*ron+.05)*goal/(vm+.05*goal*pos)
        assert v['D']>0 and v['D']+2*v['Dead']*F<1
        P=1/F;span=math.ceil(max(12*L/R,.006)*F)*P
        ref=pwm_ref(v)
        t,a=self.solve(m,key,v,span,P/50/fine,[0,.0005,.002,span-P*.25,span])
        dc,i,z,u=a
        def tail(y):return stats(t,y,span-10*P,span)
        current=tail(i if pos else -i);s=tail(z);supply=tail(dc)
        # Fraction of PWM cycle for which the sense leg is carrying phase current
        sampled=tail((np.abs(z)>.001).astype(float))[0]
        err=abs(current[0]-ref['i_mean'])
        self.errors.extend([(key,'i_average_A',err,.003),(key,'i_pp_A',abs(current[3]-ref['i_pp']),.002)])
        p_in=supply[0]*vm;p_copper=current[4]**2*R
        p_fet=current[4]**2*2*ron;p_sense=s[4]**2/.05
        drift=p_in-p_copper-p_fet-p_sense
        settle=np.where(abs(i)>=current[0]*.9)[0]
        d=dict(case=key,VM_V=vm,command_scenario_A=goal,direction=1 if pos else -1,phase_R_ohm=R,phase_L_mH=L*1000,
          switch_kHz=F/1000,D=v['D'],Ron_mohm=ron*1e3,phase_mean_A=current[0],phase_pp_mA=current[3]*1e3,
          peak_A=current[2],rms_A=current[4],analytic_A=ref['i_mean'],error_mA=err*1000,first90_ms=float(t[settle[0]]*1e3)if len(settle)else None,
          Idc_avg_A=supply[0],Pdc_W=p_in,Pwinding_W=p_copper,PFET_cond_W=p_fet,PR9_W=p_sense,balance_mW=drift*1e3,
          valid_R9_pct=sampled*100,Vsh_low_mV=s[1]*1e3,Vsh_high_mV=s[2]*1e3)
        self.leg.append(d)
        return d
    def rail(self,key,vm=17.3,io=.25,after=None,fine=1,cap=67.6e-6,F=1.1e6,r=.65,L=10e-6):
        m=buck();v=m.params|dict(Vs=vm,Ibase=io,Istep=io if after is None else after,
            Cap=cap,F=F,Ron=r,L1=L,StepT=22/F)
        v['D']=round((.794*6.49+io*(v['Ron']+v['RL']))/vm,4) # common 10,000-tick grid per period
        ex=buck_exact(v)
        v.update(Iinit=ex['Iinit'],Vinit=ex['Vinit'])
        P=1/F;span=55*P
        t,a=self.solve(m,key,v,span,P/(50*fine),[0,20*P,22*P,22*P+10e-6,span])
        i,il,y=a
        def tail(z):return stats(t,z,P,21*P)  # 20 full periods ending before the ESR step, no edge in baseline
        s=tail(y);sl=tail(il);sdc=tail(i)
        self.errors.extend([(key,'5V_DC',abs(s[0]-ex['V5_avg']),.001),
            (key,'IL_pp',abs(sl[3]-ex['IL_pp']),.003),(key,'5V_pp',abs(s[3]-ex['V5_pp']),.00008)])
        d=dict(case=key,VM_V=vm,Iload_A=io,Istep_A=v['Istep'],Cout_uF=cap*1e6,F_Hz=F,D=v['D'],
          DC_V=s[0],Vpp_mV=s[3]*1e3,IL_pp_A=sl[3],IL_min_A=sl[1],IL_max_A=sl[2],ccm=bool(sl[1]>0),error_uV=abs(s[0]-ex['V5_avg'])*1e6,
          V_10us_after=np.interp(v['StepT']+10e-6,t,y),V_20us_after=np.interp(v['StepT']+20e-6,t,y),
          P_switch_ohmic_W=r*sl[4]**2,P_inductor_ohmic_W=v['RL']*sl[4]**2,open_loop_min_V=y.min(),open_loop_max_V=y.max())
        self.buck.append(d);return d
    def export(self):
        (RESULTS/'cases.json').write_text(json.dumps(self.meta,indent=2,allow_nan=False),'utf8')
        for n,d in [('link',self.bus),('phase',self.leg),('buck',self.buck)]:
            if d:savecsv(n+'.csv',d)
        rows=[dict(case=key,comparison=item,absolute_error=err,limit=lim,passed=bool(err<=lim))for key,item,err,lim in self.errors]
        if rows:savecsv('numeric_checks.csv',rows)
        fail=[r for r in rows if not r['passed']]
        print('CHECKED',len(rows),'NUMERICAL MISMATCHES',len(fail),fail[:2],flush=True)
        return fail
    def run(self):
        for nom in [12,18,24]:
            self.link('step_'+str(nom),dict(Vs=nom))
        self.link('step_18_fine',dict(Vs=18),dt=.5e-6)
        self.link('short_pulse',dict(Vs=24,Iarm0=1.4,Iarm1=1.4,Iload1=-.5,Tpulse=.0001))
        self.link('shared_heavy',dict(Vs=24,Iarm1=2.88,Iload1=.42))
        self.link('dedicated_pair',dict(Vs=24,Rcom=.05,Rtail=.16,Iarm1=2.88,Iload1=.42))
        self.link('upper_tolerance',dict(Vs=25.2,Iarm0=.15,Iarm1=.4,Iload0=.03))
        self.link('warm_contacts',dict(Vs=12,Rcom=.35,Rtail=.32,Iarm1=2.88))
        self.link('nominal_hold',dict(Vs=24,Iarm0=1.4,Iarm1=2.2,Iload0=.04,Iload1=.13))
        self.link('regen_small',dict(Vs=24,Iload1=-.5,Tpulse=.0006,Iarm1=1.4))
        self.link('regen_fine',dict(Vs=24,Iload1=-.5,Tpulse=.0006,Iarm1=1.4),dt=.5e-6)
        self.link('regen_stress',dict(Vs=24,Iload1=-1.,Tpulse=.001,Iarm1=1.4))
        self.link('regen_Cminus20',dict(Vs=24,Iload1=-.5,Tpulse=.0006,Iarm1=1.4,Cvm=89.52e-6))
        self.link('regen_lower_bus',dict(Vs=18,Iload1=-.5,Tpulse=.0006,Iarm1=1.4))
        self.link('axis_unload',dict(Vs=24,Iarm0=2.85,Iarm1=.2,Iload0=.12,Iload1=.03))
        for nom in (12,18,24):
            self.link('cold_'+str(nom),dict(Vs=nom,Iarm0=0,Iarm1=0,Iload0=0,Iload1=0),dt=.25e-6,span=.0045,cold=True)
        self.link('cold_24_fine',dict(Vs=24,Iarm0=0,Iarm1=0,Iload0=0,Iload1=0),dt=.125e-6,span=.0045,cold=True)
        for nom in (12,18,24):
            self.phase('phase_'+str(nom),vm=nom-.7)
            self.phase('reverse_'+str(nom),vm=nom-.7,pos=0)
        self.phase('phase_18_fine',fine=2)
        self.phase('phase_lowL',L=.0032);self.phase('phase_highL',L=.0048)
        self.phase('phase_40k',F=40000);self.phase('phase_16k',F=16000)
        self.phase('phase_hot',ron=.06,R=6.72,D=self.leg[2]['D'])
        self.phase('phase_fixedD_lowR',R=4.48,D=self.leg[2]['D'])
        self.phase('phase_hold',goal=.2)
        for i in [10,20,30]:self.phase('duty_'+str(i),D=i/100)
        for nom in (12,18,24):
            for current in (.25,.45,.60):self.rail('buck_%d_%d'%(nom,round(current*100)),vm=nom-.7,io=current)
        self.rail('buck_18_fine',fine=2)
        self.rail('rail_step',after=.45);self.rail('rail_step_C_half',cap=33.8e-6,after=.45)
        self.rail('rail_step_local',cap=45.5e-6,after=.45);self.rail('rail_step_derated',cap=22.75e-6,after=.45)
        self.rail('rail_L80',vm=23.3,L=8.e-6,io=.45)
        for n1,n2,metrics in [
            ('step_18','step_18_fine',['J1_min_V','VM_min_V','source_peak_A']),
            ('cold_24','cold_24_fine',['VM_max_V','tail_peak_A']),
            ('regen_small','regen_fine',['VM_max_V','PA3_reconstructed_max_V']),
            ('phase_18','phase_18_fine',['phase_mean_A','phase_pp_mA']),
            ('buck_18_25','buck_18_fine',['DC_V','Vpp_mV','IL_pp_A'])]:
            cases={s['case']:s for s in self.bus+self.buck+self.leg}
            for k in metrics:self.errors.append((n1,'step_halved_relative_'+k,float(abs(cases[n1][k]/cases[n2][k]-1)),.005))
        assert self.bus[0]['J1_min_V']<self.bus[1]['J1_min_V']<self.bus[2]['J1_min_V']
        assert self.leg[-3]['phase_mean_A']<self.leg[-2]['phase_mean_A']<self.leg[-1]['phase_mean_A']
        assert self.buck[0]['IL_pp_A']<self.buck[3]['IL_pp_A']<self.buck[6]['IL_pp_A']
if __name__=='__main__':
    reference()
    with Bench()as b:
        a=Trial(b)
        try:a.run()
        finally:errors=a.export()
    if errors:raise ValueError('Inspect numeric_checks.csv before reporting')
