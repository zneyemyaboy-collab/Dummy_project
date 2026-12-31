"""Preliminary dimensional and electrical calculations; no component or field measurements."""
from design import *
from itertools import product
from math import sin,pi,asin
def audit():
 a=controller()
 def ohms(ref):
  s=a.parts[ref].val.split()[0];return float(s[:-1])*dict(k=1000,m=.001,R=1)[s[-1]]
 top,bottom,internal=75.,13.64,10.
 total=(ohms('R11')+ohms('R12'))/1000.
 def volts(t):return 1+top*(internal+t)/((top+internal+t)*bottom)
 def trip(h,l,r=.001):
  up,dn=ohms(h),ohms(l)
  bounds=[(1.2*(1+tol))*(1+up*(1+x)/(dn*(1+y)))+up*(1+x)*leak for tol,x,y,leak in product([-.02,.02],[-r,r],[-r,r],[-150e-9,150e-9])]
  return [min(bounds),1.2*(1+up/dn),max(bounds)]
 r=ohms('R17');imax=18000/r
 rd=.025;scale=20*rd
 def inlet(v,amps,eff=.85,drop=.6):
  return (amps+.10)*6/(eff*(v-drop))
 therm={f'{i:.1f}A':dict(shunt=i*i*rd,efuse_max_53mOhm=i*i*.053,
    v_terminal_before_wires=6-i*(rd+.053),
    v_terminal_at_example_005ohm_cable=6-i*(rd+.053+.05),
    input_A_at_24=inlet(24,i),input_A_at_20=inlet(20,i),
    module_loss_85pct=(i+.1)*6*(1/.85-1)) for i in [0.,.6,1.4,1.8,2.,2.16]}
 raw=[volts(total*f)for f in [.999,1,1.001]]
 ov=trip('R15','R16');uv=trip('R13','R14');pg=trip('R21','R22')
 readings=[dict(I_mA=i,V=1.65+scale*i/1000,adc=round((1.65+scale*i/1000)*4095/3.3)) for i in (-2000,-500,0,100,500,1000,1400,1800,2000)]
 result=dict(nominal_trim_kOhm=total,raw6V_by_trim_tolerance=raw,raw_if_trim_open=1+top/bottom,
   tps_rising_UVLO_V=uv,tps_rising_OVP_V=ov,tps_rising_PG_V=pg,limit_A_nominal=imax,
   limit_A_datasheet_at_9k=[1.84,2.16],shdn_off_upper_V=1e-5*ohms('R18'),
   ramp_ms_nominal=6*22e-9/(2e-6*25)*1000,
   output_cap_uF_nominal_excl_servo=22+2.2+1+100+1,capacity_max_uF=330,
   thermal_W_and_drop_V=therm,main_current_adc_mA_per_count=3300/(scale*4095),
   monitor_V_per_A=27.9e-6*ohms('R20'),sample_rate_Hz=72000000/9000,
   scan_time_us_4chan=4*(71.5+12.5)/12,RC_fc_Hz=1/(2*pi*1000*1e-7),
   current_examples=readings,
   motion=dict(swing_deg=2*asin(33/40)*180/pi,at_mid_mm_per_tick=40*2*pi/16384,
    at_mid_1p5deg_inl_mm=40*sin(1.5*pi/180),raw_backlash_full_gap_mm=.25,rail_margin_mm=1.25),
   risk='No full-stack guarantee: 6V accuracy + temperature + 4% typical transient can cross OVP. IMON is not specified below 0.6A. Measure rail and phase on the bench; do not increase limits to hide a trip.')
 assert abs(raw[1]-6)<.001 and 6.18<ov[0]<ov[2]<6.6 and 5<uv[0]<uv[2]<5.5
 assert imax==2.0 and result['shdn_off_upper_V']<.8 and result['scan_time_us_4chan']<125
 assert readings[0]['V']>.06 and readings[-1]['V']<3.1
 assert a.pin('U6.8').net==a.pin('R35.1').net=='VSERVO' and a.pin('U6.1').net==a.pin('R35.2').net=='JR6'
 assert [a.pin(n).net for n in ('U6.3','U6.7')]==[V,G]
 assert [a.pin(n).net for n in ('R36.1','R36.2')]==['IA_OUT','IA_ADC']
 (BASE/'reports/power-sampling.json').write_text(json.dumps(result,indent=2),encoding='utf8')
 print(raw,ov,uv,pg)
 print(therm['1.4A'],result['motion'])
if __name__=='__main__':audit()
