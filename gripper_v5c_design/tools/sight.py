from scene import *
import plates as p
from fov import targets,project
def pictures():
 p.setup(2250,1410,'指尖视角   /   K230 · OV5647','相机相对工具轴倾斜 44°。原 400 × 240 标定内参，画面按比例放大，显示空爪。','04')
 d=p.d
 for j,g in enumerate((3,12,33,66)):
  x=95+(j%2)*1090;y=347+(j//2)*470
  p.txt(x,y-34,str(g)+' mm',32,p.ink,True,True)
  a=render(scene('B',g),size=(687,412),aa=2,lens=44.)
  d.rectangle((x,y,x+687,y+412),fill='#dde5e9')
  p.im.paste(a,(x,y),a)
  for i,(tag,name,c) in enumerate([('fine','精细区',p.red),('mouth','指腹',p.mint)]):
   v=project([targets('B',g)[tag]],44.)[0]
   u0=x+(v[0]+.5)*687/400;v0=y+(v[1]+.5)*412/240
   for k in (-1,1):
    p.rule(u0+4*k,v0,u0+15*k,v0,c,2);p.rule(u0,v0+4*k,u0,v0+15*k,c,2)
   p.txt(x+733,y+118+i*116,name,27,c,True)
   p.txt(x+733,y+162+i*116,'(%.0f, %.0f) px'%(v[0],v[1]),24,p.muted,False,True)
 p.rule(78,1286,2172,1286)
 p.txt(82,1345,'两个十字对应不同工作位置。新指尖、支架和实机分辨率确定后，重新标定工具中心与手眼关系。',29,p.muted)
 p.save('B-CAN-镜头视角')
def gauge():
 q=scene('Gauge')
 im=bg(render(q,(1170,714),scale=16.9,cent=(0,0,5.5),eye=(.76,-.32,1.12),up=(1,0,0),aa=2))
 im.save(PICT/'slot-gauge.png')
if __name__=='__main__':pictures();gauge()
