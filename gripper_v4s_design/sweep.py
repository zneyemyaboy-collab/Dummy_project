"""Repeated BREP samples with independent analytic slot/lever checks."""
from hardware import *
import csv
if __name__=='__main__':
 report={}
 for g in (0,1,4,8,12,16,20,24,25,28,32,33,36,40,44,48,52,56,60,64,65,66):
  p={**items(g),**hardware(g),**extras(),**j6hardware()}
  hits=check(p,skip=(g not in [0,25,33,66]))
  print(g,len(p),hits,flush=True)
  report[g]=hits
 (OUT/'jaw_boolean.json').write_text(json.dumps(report,indent=2))
 assert not any(report.values())
 with (OUT/'travel.csv').open('w',encoding='utf-8-sig',newline='') as f:
  cw=csv.writer(f);cw.writerow(['总开度mm','单侧滑块中心mm','相对中位舵盘角deg','滚子Y绝对值mm','10N每指所需扭矩Nm_效率80%','0.30Nm每指力N_效率80%','滚子与槽最小单边间隙mm','滑块距导轨末端mm'])
  for i in range(6601):
   g=i/100;c,theta,y=kin(g)
   clear=4.125-4-max(0,10.825-y,y-20.675)
   assert abs(2*(MID-20*math.sin(math.radians(theta))-C0)-g)<1e-8
   assert clear>.10 and 60-c-11.25>=1.249 and c-14.5>=0
   cw.writerow([round(x,5) for x in [g,c,theta,y,2*10*y/800,.30*.8*1000/(2*y),clear,60-c-11.25]])
 print("passed 6601 positions: closed-form kinematics")
