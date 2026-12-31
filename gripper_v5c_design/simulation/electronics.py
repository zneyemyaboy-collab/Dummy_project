"""Sensitivity calculations. Deliberately separate conditional estimates from PLECS solves.
No hardware access. Parameters not published for the exact build are sweep inputs only.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
from pathlib import Path
import numpy as np,math,json,csv
from scipy.linalg import expm
from experiments import savecsv
from make_models import RESULTS
def sense():
    # Positive sign is chosen by the oriented shunt sense nodes. Magnitudes are independent of this choice.
    n=60000;rng=np.random.default_rng(280013)
    def tol(t):return rng.uniform(1-t,1+t,n)
    gs=0.05*6.65;adc=3.3/4096;rr=15400/16400*1000;c=1.1e-6;tau=rr*c
    # ADC reference = VDDA. Differential amplifier gain errors and shunt tolerances are independent.
    vdd=3.3*tol(.02);rs=.05*tol(.01);pos=6.65*tol(.01)/tol(.01);neg=6.65*tol(.01)/tol(.01)
    ref=vdd/(1+tol(.01)/tol(.01))+rng.uniform(-.002,.002,n)
    vos=rng.uniform(-.0035,.0035,n)
    def raw(i):
        plus=(ref+pos*rs*i)/(1+pos)
        out=(plus+vos)*(1+neg)
        counts=np.clip(np.floor((out/vdd)*4096+.5),0,4095)
        return (counts*adc-1.65)/gs
    zero=raw(0)
    rows=[]
    for i in [-1.5,-.6,-.2,0,.2,.6,1.5]:
        sample=raw(i);error=sample-i;error1=error-zero
        for key,z in [('raw',error),('after_zero',error1),('two_point',sample*0+(sample-zero)/(raw(1.)-zero)-i)]:
            rows.append(dict(model=key,setpoint_A=i,abs_median_mA=np.median(abs(z))*1e3,
                             abs_P95_mA=np.quantile(abs(z),.95)*1e3,abs_peak_in_sample_mA=max(abs(z))*1e3))
    savecsv('sense_tolerance.csv',rows)
    # Static linear tolerance study only. No claim about the proprietary 0x38 conversion or tracking.
    out={'peak_transfer_mV_per_A':gs*1e3,'adc_mA_per_lsb':adc/gs*1e3,'voltage_mV_per_lsb':adc*16.4*1e3,
        'VM_tau_ms':tau*1e3,'VM_3dB_Hz':1/(2*np.pi*tau),'shunt_range_at_0p6A_V':[1.65-.6*gs,1.65+.6*gs],
        'shunt_range_at_1p5A_V':[1.65-1.5*gs,1.65+1.5*gs],'shunt_range_at_3A_V':[1.65-3*gs,1.65+3*gs],
        'GS_amplified_offset_mA':.0035*7.65/gs*1e3,'GS_single_pole_closed_loop_Hz':6e6/7.65,
        'duration_us_and_PA3_fraction':{str(t):1-math.exp(-t*1e-6/tau)for t in (10,50,100,200,600,1000,5000)},
        'samples':n,'rng_seed':280013,'case_600mA':[r for r in rows if r['setpoint_A']==.6],
        'ideal_encoder_deg':360/16384,'travel_per_turn_mm':24*math.pi,'theoretical_aperture_um_count':24*math.pi/16384*1e3,
        'equiv_motion_deadband_mm':38*24*math.pi/16384,'end_step_mm':64*24*math.pi/16384,
        'speed_5rpm_mm_s':24*math.pi*5/60,'max_12rpm_mm_s':24*math.pi*12/60}
    assert abs((24*math.pi)*14341.77/16384-66)<.0005
    # MD8942 feedback bound. Do not treat the feedback bound as a vendor-verified rail or a ripple result.
    out['aux_nominal_V']=.794*(1+54.9/10)
    out['aux_bound_at_1pct_V']=[.778*(1+5.49*.99/1.01),.810*(1+5.49*1.01/.99)]
    out['LDO_loss_W']={str(i):i*(out['aux_nominal_V']-3.3) for i in (.05,.10,.15,.3)}
    return out
def installation():
    rows=[]
    for source in (12,18,24):
      for arm in (1.4,2.2,2.88):
       for phase in (.2,.4,.6):
        for temp in ('room','warm'):
         # Vector magnitude I. Phase_A and B currents = I*cos and I*sin.
         # Single effective switching leg per phase, triangular transition energy for a two-edge cycle.
         warm=temp=='warm'
         R=6.72 if warm else 5.6
         ron=.060 if warm else .030
         iaux=.145 if warm else .095
         eta=.78 if warm else .85
         p5=.794*6.49*iaux
         # Iaux includes gate supply, encoder, LDO in, CAN and controller.
         p_electronic=p5/eta
         f=20000;t_edge=180e-9 if warm else 100e-9
         I=.12
         for _ in range(35):
            j1=source-.22*arm-.40*I
            vm=j1-.32-.12*I
            p_sw=.5*vm*(4/math.pi*phase)*t_edge*f
            p_coil=R*phase**2
            p_h=(2*ron+.05)*phase**2
            p_divider=vm**2*(1/16400+1/64900)
            I=(p_electronic+p_sw+p_coil+p_h+p_divider)/vm
         p_diode=I*(.32+.07*I)
         p_fuse=.05*I**2
         p_board=p_electronic+p_sw+p_h+p_diode+p_fuse+p_divider
         assert abs(p_board+p_coil-j1*I)<1e-7
         d=dict(V_supply_V=source,arm_A=arm,vector_A=phase,case=temp,VM_V=vm,V_J1_V=j1,DC_in_A=I,
          front_A=I+arm,screen_3A_remaining_A=3-I-arm,coil_W=p_coil,bridge_cond_W=p_h,bridge_transition_W=p_sw,
          regulator_input_W=p_electronic,aux_reg_loss_W=p_electronic-p5,
          D1_W=p_diode,fuse_W=p_fuse,divider_W=p_divider,board_eq_W=p_board,
          assumed_aux_A=iaux,assumed_eff=eta,assumed_winding_ohm=R)
         for theta in (25,45,70):
            for t in (60,300):
                d[f'board_rise_Theta{theta}_{t}s_K']=p_board*theta*(1-math.exp(-t/180.))
         rows.append(d)
    savecsv('electrothermal.csv',rows)
    z=[r for r in rows if r['arm_A']==2.2 and r['vector_A']==.6]
    # Contact imbalance sensitivity. 30 mOhm is a scenario contact resistance. Not a current rating.
    contacts=[]
    for total in (2.2,2.62,3,3.30):
        for r in (1.,1.5,2.,1000000.):
            a=total*r/(r+1);b=total-a
            contacts.append(dict(trunk_A=total,R_ratio='open'if r>100 else r,
             high_pin_A=a,low_pin_A=b,one_pin_30mohm_mW=a*a*.03*1000,drop_one_polarity_mV=a*.03*1000))
    savecsv('contacts.csv',contacts)
    return z
def ramps():
    # Fully discharged input. Second-order linear solution after Vf crossing. Neglect TVS/leakage.
    # One cold ramp, zero other load, no hot plugging. A real PSU limit would change the fastest cases.
    results=[]
    for vs in (12,18,24):
      for ms in (0.,.05,.1,.25,.5,1,2,5,10,20):
        R,L,C,vf=.58,2e-6,111.9e-6,.32
        Tr=ms*1.e-3*(1-vf/vs)
        span=Tr+1.1e-3; dt=.15e-6
        # During the ramp x=[I,VC,Vdrive,1], then a constant source. Use eigenmodes for full time history.
        A=np.array([[-R/L,-1/L],[1/C,0.]])
        eig,T=np.linalg.eig(A);inv=np.linalg.inv(T)
        def expvec(v,t):return np.real(T@((inv@v)[:,None]*np.exp(eig[:,None]*t[None,:])))
        a=np.array([[0.],[vs-vf]])
        if Tr>0:
            t=np.linspace(0,Tr,max(101,int(Tr/dt)+1))
            ramp=(vs-vf)/Tr;xc=np.array([C*ramp,-R*C*ramp])
            x=xc[:,None]+np.array([[0],[ramp]])*t-expvec(xc,t)
            start=x[:,-1]
        else:
            t=np.array([0.]);x=np.zeros((2,1));start=x[:,0]
        tail=np.linspace(0,span-Tr,9000)
        y=expvec(start-a[:,0],tail)+a
        tt=np.r_[t,Tr+tail];i=np.r_[x[0],y[0]]
        vm=np.r_[x[1],y[1]]+i*.06
        assert abs(vm[-1]-(vs-vf))<.002 and i.min()>-.0005
        results.append(dict(source_V=vs,rise_ms=ms,peak_A=i.max(),charge_mC=np.sum(np.diff(tt)*(i[:-1]+i[1:])*.5)*1e3,peak_VM_V=vm.max()))
    savecsv('source_ramps.csv',results)
    data=list(csv.DictReader((RESULTS/'link.csv').open(encoding='utf-8-sig')))
    for vs in (12,18,24):
        exact=next(r['peak_A']for r in results if r['source_V']==vs and r['rise_ms']==0)
        plc=float(next(row['tail_peak_A'] for row in data if row['case']=='cold_'+str(vs)))
        assert abs(exact/plc-1)<.001
    x=next(r for r in data if r['case']=='regen_small')
    v0=float(x['V0_VM'])
    return {'at24':[r for r in results if r['source_V']==24],
        'energy_to_raise_VM_mJ':{str(v):.5*111.9e-6*(v*v-v0*v0)*1e3 for v in (24,26,28.9,35)},
        'winding_energy_mJ':.5*.004*.6**2*1e3,'V0':v0}
if __name__=='__main__':
    data=dict(sense=sense(),electrothermal=installation(),ramp=ramps())
    (RESULTS/'electronics.json').write_text(json.dumps(data,indent=2),'utf8')
    print('PASS, ADC, sensitivity, electrothermal, cold ramps with reference checks.')
    print([(round(k['rise_ms'],2),round(k['peak_A'],3))for k in data['ramp']['at24']])
    print([(v['V_supply_V'],v['case'],round(v['DC_in_A'],3),round(v['board_eq_W'],3))for v in data['electrothermal']])
