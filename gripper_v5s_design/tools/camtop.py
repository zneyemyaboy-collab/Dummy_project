"""Assess an alternative output angle without issuing any joint commands."""
import plates as pl
from whole import *
def fixed(n):
 return n.startswith(('EC-','HS-35','S01','S02','Arm-','00-','HW-J6','REF-Mini8','S62-','JW-','S6-'))
def sample(k,up):
 q=scene(k,33,True,arm=True)
 d={}
 T=matx(105);H=T@matz(180 if up else 0)
 for n,(v,i,c,f)in q.items():d[n]=(v@(T if fixed(n) else H).T,i,c,f)
 floor=d['Arm-169'][0][:,2].min()
 def lowest(cond):return min((float(v[0][:,2].min()-floor),n)for n,v in d.items()if cond(n))
 cam,cn=lowest(lambda n:n.startswith('K'));tip,tn=lowest(lambda n:not fixed(n) and not n.startswith('K'))
 pcb,pn=lowest(lambda n:n=='K-REF-PCB')
 o,R=look(ANGLE[k]);lens=(H@o)[2]-floor;el=math.degrees(math.asin(float((H@R)[2,2])))
 return d,{'camera_low':round(cam,2),'camera_part':cn,'hand_low':round(tip,2),'hand_part':tn,'PCB_low':round(pcb,2),'lowest_hand_and_camera':round(min(cam,tip),2),'lens_mm':round(float(lens),2),'elevation_deg':round(el,2)}
def compare():
 pl.setup(2200,1550,'相机放在腕部哪一边？','同一机械臂姿态和 33 mm 开度。右图把谐波输出端连同夹爪绕工具轴旋转 180°，主臂未动。','06')
 r={}
 for row,k in enumerate('AB'):
  r[k]={}
  for i,ud in enumerate(('下置','上置')):
   d,t=sample(k,i==1);r[k][ud]=t
   x=86+1040*i;y=360+490*row
   # Both images have the same angle, translation, projection and scale.
   W,H=951,385
   eye=(1.,-.13,.11);center=(0,75,-28)
   frag=render(d,(W,H),scale=1.29,cent=center,eye=eye,aa=2)
   pl.im.paste(frag,(x,y),frag)
   if not row:pl.txt(x+65,325,ud,34,pl.red if not i else pl.mint,True)
   pl.txt(x+40,y+87,k,42,pl.ink,True,True)
   pl.txt(x+96,y+88,'连杆' if k=='A' else '同轴步进',27,pl.muted)
   pl.txt(x+63,y+390,'末端最低点',24,pl.muted)
   pl.txt(x+63,y+437,'%.1f mm'%t['lowest_hand_and_camera'],34,pl.ink,True,True)
   pl.txt(x+412,y+421,'镜头'+('向下' if i else '向上')+' %.0f°，光心高 %.1f mm'%(abs(t['elevation_deg']),t['lens_mm']),24,pl.muted)
  pl.rule(78,y+473,2122,y+473)
 pl.rule(1095,300,1095,1321)
 pl.txt(80,1391,'高度以底座底面为基准，未计脚垫与线缆。此姿态下，上置让夹爪下方多出约 52 mm。',30,pl.ink,True)
 pl.txt(80,1470,'两种朝向看指尖的相对视角相同。朝向改变会影响背景、走线与外部避碰，实际安装后需要重新确认手眼变换。',25,pl.muted)
 pl.save('K230-上下对比')
 print(r)
 (ROOT/'reports/orientation.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8')
if __name__=='__main__':compare()
