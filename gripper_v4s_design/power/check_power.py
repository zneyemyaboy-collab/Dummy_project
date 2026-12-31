"""Design calculations only. No instrumentation, switching or drive commands."""
from pathlib import Path
import json,csv
base=Path(__file__).resolve().parent
nodes={
 'BUS24':['JIN.1','F1.1'],
 'FUSED':['F1.2','K1.NO_IN'],
 'ARMED':['K1.NO_OUT','D1.A'],
 'VIN_LOCAL':['D1.K','C1.+','C1B.+','U1.2','U1.3','U1.4','TP1'],
 'P0':['JIN.2','JP1.2','C1.-','C1B.-','U1.5','U1.6','U1.7','U1.8','C2.-','C3.-','PROTECT.GND','JS.GND','U3.3','C4.-','C5.-','C7.-','U2.5','R3.2','TP0'],
 'CTRL':['U1.1','JP1.1'],
 'OUT6_RAW':['U1.9','U1.10','U1.11','RT1.1','C2.+','PROTECT.IN','TP2'],
 'TRIM_MID':['RT1.2','RT2.1'],
 'TRIM':['RT2.2','U1.12'],
 'VS6':['PROTECT.OUT','JS.V+','C3.+','TP3','U3.2','C4.+'],
 'VISO33':['U3.1','U2.8','C5.+','C7.+'],
 'PWM_B':['U2.6','R2.1'],
 'SERVO_SIG':['R2.2','R3.1','JS.S'],
 'LOGIC33':['JLOG.VCC','U2.1','U2.3','C6.+'],
 'LOGIC_GND':['JLOG.GND','U2.4','C6.-','R1.2'],
 'PWM_A':['JLOG.CH0','U2.2','R1.1']
}
nc=['U2.7']
def calculate():
 # K78X6-3AR3 manual A/5, trim down, kOhm
 r1,r2,r3=75.,13.64,10.
 def vo(rt):
  return 1.0+(r1*(r3+rt)/(r1+r3+rt))/r2
 rt=(r1*(6-1)*r2)/(r1-(6-1)*r2)-r3
 return {'Rtrim_kohm':round(rt,6),'selected_kohm':732+10.2,
         'Vout_nominal_V':round(vo(742.2),6),
         'Vout_for_trim_tolerance_only_V':[round(vo(742.2*a),6) for a in [.999,1.001]],
         'Vout_trim_open_V':round(1+r1/r2,5),
         'outcap_nom_uF':22+100+1,'U1_cap_ceiling_uF':330,
         'Ibus_A_at_eta_0.85_and_diode_Vf_0.6':{f'{v}V_in_{i}A_out':round(6*i/(.85*(v-.6)),3) for v in [20,24,28] for i in [1.4,2,3]},
         'loss_U1_18W_85pct_W':round(18/.85-18,2),'V_drop_for_loop_ohms_at_3A':{str(v):round(v*3,3) for v in [.03,.05,.1,.15]}}
def check():
 pins={p:n for n,ps in nodes.items() for p in ps}
 assert len(pins)==sum(map(len,nodes.values()))
 for device,count in [('U1',12),('U2',8),('U3',3)]:
  assert all((device+'.'+str(i) in pins)^(device+'.'+str(i) in nc) for i in range(1,count+1))
 assert pins['U1.12']=='TRIM' and pins['U1.1']=='CTRL' and pins['U2.8']=='VISO33'
 assert pins['JLOG.GND']!=pins['JS.GND'] and pins['JS.V+']!='LOGIC33'
 d=calculate()
 assert abs(d['Vout_nominal_V']-6)<.001 and d['outcap_nom_uF']<d['U1_cap_ceiling_uF']
 (base/'power_calc.json').write_text(json.dumps(d,indent=2))
 with (base/'6V-netlist.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(['网络','连接点（接口和保护为功能级定义）'])
  for net,p in nodes.items():w.writerow([net,' / '.join(p)])
  w.writerow(['NC',' / '.join(nc)])
 print(len(pins),'reference connections. Trim calculated',d)
if __name__=='__main__':check()
