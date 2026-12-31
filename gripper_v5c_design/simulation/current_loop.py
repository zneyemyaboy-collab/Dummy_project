"""Test a stated reference PI loop on a two-phase averaged RL load.
This does not emulate the closed-source Makerbase current controller or derive gains for hardware.
"""
import os,math,json
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
from experiments import savecsv,RESULTS
def simulate(vm,r,l,rpm,bias=0.,sample=20000,delay=1,goal=.6,log=False):
    dt=1/sample;duration=.25;N=round(duration*sample);t=np.arange(N)*dt
    w=rpm*math.pi/30
    # 1.8 degree reference motor. Free angle runs at imposed mechanical speed. No torque/load model.
    elec=50*w*t
    off=1e-3
    a=np.stack([np.cos(elec),np.sin(elec)],axis=1)
    ref=(goal*(t>=off))[:,None]*a
    emf=.07*w*a
    # Illustrative PI bandwidth of 800 Hz, based on 4 mH / 5.71 ohm reference plant.
    kp=2*np.pi*800*.004;ki=2*np.pi*800*5.71
    eR=r+.11;pole=math.exp(-dt*eR/l)
    q=3.3/4096/.3325
    i=np.zeros_like(ref);cmd=np.zeros_like(ref);z=np.zeros(2)
    idx0=round(off*sample)
    # Both channels start with zero excitation. Residual offsets switched into measurement at command time.
    for k in range(N-1):
        m=np.round((i[k]+(bias if k>=idx0 else 0))/q)*q
        e=ref[k]-m
        bound=.9*vm
        u=kp*e+z
        cmd[k]=np.minimum(bound,np.maximum(-bound,u))
        z+=ki*dt*e+0.35*(cmd[k]-u)
        v=cmd[k-delay] if k>=delay else 0.
        i[k+1]=pole*i[k]+(1-pole)*(v-emf[k])/eR
    mag=np.sqrt(np.sum(i*i,axis=1));mask=t>=.05
    err=np.linalg.norm(i-ref,axis=1)
    i90=np.flatnonzero((t>=off)&(mag>=.9*goal))
    rms=float(np.sqrt(np.mean(err[mask]**2)))
    if log:np.savetxt(RESULTS/'traces'/f'pi_{round(vm)}_{rpm}_{round(1000*bias)}.csv',
        np.column_stack((t,*ref.T,*i.T,*cmd.T)),fmt='%.10g',delimiter=',',header='t_s,A_ref_A,B_ref_A,A_A,B_A,A_cmd_V,B_cmd_V',comments='')
    return dict(VM_V=vm,coil_R_ohm=r,coil_L_mH=l*1000,rpm=rpm,bias_mA=bias*1000,loop_rate_Hz=sample,
        delay_samples=delay,step_A=goal,first90_ms=(t[i90[0]]-off)*1000 if len(i90)else -1.,
        peak_magnitude_A=mag.max(),steady_magnitude_A=mag[mask].mean(),reached_90=bool(len(i90)),steady_magnitude_reaches_90=bool(mag[mask].mean()>=.9*goal),tracking_vector_rms_mA=rms*1000,
        peak_command_V=np.max(abs(cmd)),saturating_duty_pct=100*np.mean(np.max(abs(cmd),axis=1)>=.9*vm-1e-10))
def main():
    rows=[]
    for vm in (11.3,17.3,23.3):
        for r in (4.48,5.6,6.72):
            for l in (.0032,.004,.0048):
                for speed in (0,5,12):
                    for e in (0,.02,.08):
                        rows.append(simulate(vm,r,l,speed,bias=e,log=vm==17.3 and r==5.6 and l==.004))
    savecsv('pi_reference.csv',rows)
    nominal=[x for x in rows if x['coil_R_ohm']==5.6 and x['coil_L_mH']==4 and x['VM_V']==17.3]
    assert all(math.isfinite(x['tracking_vector_rms_mA']) and math.isfinite(x['peak_magnitude_A']) for x in rows)
    # Non-achievement is a test result. Preserve every negative sentinel and list all failed cases.
    not90=[x for x in rows if x['first90_ms']<0]
    print('Never reached 90 percent (recorded as -1 ms):',len(not90))
    print('Below 90 percent of steady magnitude:',sum(x['steady_magnitude_A']<.9*x['step_A'] for x in rows))
    savecsv('pi_unreached.csv',not90)
    assert all(x['first90_ms']>=0 for x in rows if x['bias_mA']==0)
    assert len(not90)>0
    assert all(nominal[j]['tracking_vector_rms_mA']<nominal[j+2]['tracking_vector_rms_mA'] for j in (0,3,6))
    print('PI scenario count',len(rows))
    for x in nominal[::3]:print({k:round(float(x[k]),5) for k in ('rpm','first90_ms','peak_magnitude_A','tracking_vector_rms_mA')})
if __name__=='__main__':main()
