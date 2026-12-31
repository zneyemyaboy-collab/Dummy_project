"""Print net-labelled pages and dimensionally consistent assembly maps from the same records as the PCB."""
from schematic import *
from inspect_route import loaded
from layout_check import padshape
import reportlab
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
import fitz
def fonts():
 for k,f in [('cn','msyh.ttc'),('b','msyhbd.ttc'),('mono','consola.ttf'),('mb','consolab.ttf')]:
  pdfmetrics.registerFont(TTFont(k,'C:/Windows/Fonts/'+f,subfontIndex=0))
class Paper:
 def __init__(self,path,w=SW,h=SH):
  self.w,self.h=w,h
  self.c=Canvas(str(path),pagesize=(w,h),pageCompression=1)
  self.c.setTitle('GV5 • 电路原理与元件位置');self.c.setAuthor('Dummy V2 / GV5')
 def t(self,x,y,s,sz=14,color=INK,font='cn',anchor='l'):
  c=self.c;c.setFont(font,sz);c.setFillColor(HexColor(color))
  ww=pdfmetrics.stringWidth(s,font,sz)
  if anchor=='r':x-=ww
  if anchor=='c':x-=ww/2
  if not (x>=0 and x+ww<=self.w+1 and y-sz/2>=0 and y+sz/2<self.h):
   raise ValueError((x,y,s,ww))
  c.drawString(x,self.h-y-.32*sz,s)
 def line(self,x,y,X,Y,col=INK,w=1):
  c=self.c;c.setStrokeColor(HexColor(col));c.setLineWidth(w);c.line(x,self.h-y,X,self.h-Y)
 def path(self,pts,fill=None,stroke=INK,lw=1,closed=True):
  c=self.c;p=c.beginPath();p.moveTo(pts[0][0],self.h-pts[0][1])
  for x,y in pts[1:]:p.lineTo(x,self.h-y)
  if closed:p.close()
  if fill:c.setFillColor(HexColor(fill))
  if stroke:c.setStrokeColor(HexColor(stroke))
  c.setLineWidth(lw);c.drawPath(p,stroke=int(bool(stroke)),fill=int(bool(fill)))
 def circle(self,x,y,r,fill,stroke=None,w=1):
  c=self.c
  if fill:c.setFillColor(HexColor(fill))
  if stroke:c.setStrokeColor(HexColor(stroke))
  c.setLineWidth(w);c.circle(x,self.h-y,r,fill=int(bool(fill)),stroke=int(bool(stroke)))
 def image(self,f,x,y,w,h):
  self.c.drawImage(str(f),x,self.h-y-h,width=w,height=h,mask='auto',preserveAspectRatio=True,anchor='c')
 def end(self):self.c.showPage()
 def save(self):self.c.save()
 def pagehead(self,title,mark,desc):
  self.t(54,49,title,30,INK,'b');self.t(self.w-52,52,mark,19,RED,'mb','r')
  self.t(55,94,desc,15,GRAY)
  self.line(52,119,self.w-52,119,INK,1.4)
 def pagefoot(self,txt):
  self.line(52,self.h-49,self.w-52,self.h-49,INK)
  self.t(53,self.h-25,txt,13,GRAY)
  self.t(self.w-52,self.h-25,'GV5    /    R1c     ·     ENGINEERING REVIEW',13,RED,'mb','r')
def draw_sheet(v,s,b):
 v.pagehead(s.title,s.mark,s.desc)
 for x,y,txt in s.headings:
  v.t(x,y,txt,18,BLUE,'b','c')
 for x,y,txt in s.notes:v.t(x,y,txt,14,GRAY)
 for name,(x,y) in s.placements.items():
  u=b.parts[name];prim,pins,h=geom(u)
  for typ,g in prim:
   if typ=='rect':
    l,t,r,bt=g;v.path([(x+l,y+t),(x+r,y+t),(x+r,y+bt),(x+l,y+bt)],'#ffffff',INK,1.5)
   else:v.path([(x+dx,y+dy) for dx,dy in g],None,INK,1.5,False)
  for q,(dx,dy,side,l,show) in zip(u.pads,pins):
   px,py=x+dx,y+dy
   v.line(px,py,px-side*l,py,INK,1.2)
   if show:v.t(px-side*(l+6),py,q.role,11.8,INK,'mono','l' if side<0 else 'r')
   if show or name.startswith(('D','L','JP')) or u.pkg=='RAD65':
    v.t(px-side*10,py-6,q.num,9.6,RED,'mono','c')
   if q.net:
    v.line(px,py,px+side*25,py,BLUE,1.3)
    v.t(px+side*29,py,q.net,13,BLUE,'mb','l' if side>0 else 'r')
    v.circle(px+side*25,py,1.7,BLUE)
   else:
    v.line(px-3,py-3,px+3,py+3,GRAY);v.line(px-3,py+3,px+3,py-3,GRAY)
  if len(pins)<=2:
   v.t(x,y-18,name,12.5,INK,'mb','c');v.t(x,y+17,u.val,11.8,GRAY,'mono','c')
  else:
   v.t(x,y-h/2-18,name+'   '+u.val,14,INK,'mb','c')
 v.pagefoot('同名网络相连。叉号为刻意悬空。数值以电子物料表为准。')
 v.end()
def pcbpage(v,b):
 main=b.tag=='A';p=14.8 if main else 16.9
 x=126 if main else 115
 y=203 if main else 168
 def xy(U,V):return x+p*U,y+p*V
 v.pagehead('主控电源板 · 元件面' if main else '角度拾取板 · 元件面','GV5-'+b.tag+'   /   PCB',
   '76 × 34 × 1.6 mm    /    四层，第二层 GND，第三层 3V3。JP1 断开，R5 不装。' if main else '16 × 40.5 × 1.0 mm    /    双层。芯片朝向磁铁，板面左上为坐标原点，长舌朝下。')
 v.path([xy(*a) for a in b.outline],'#edf4f3',INK,1.9)
 def color(n):
  return {'GND':'#96b0b2','3V3':'#70b59c','VSERVO':'#cc5e4b','JR6':'#b1272b','VIN':'#dfb14c','RAW6':'#ea9559','CANL':'#709ac3','CANH':'#a987c0'}.get(n,'#b8c7ce')
 if main:
  for t in b.route:
   if t['l']==0 and t['w']>.7:v.path([xy(*q) for q in t['pts']],None,color(t['net']),t['w']*p,False)
 for u in b.parts.values():
  for a in u.pads:
   v.path([xy(*k) for k in padshape(a).exterior.coords],color(a.net),None)
   if a.drill:v.circle(*xy(a.x,a.y),p*a.drill/2,'#ffffff',GRAY,.65)
  if u.ref.startswith('H'):continue
  xx,yy,w,h,_=u.body;X,Y=xy(xx,yy)
  v.path([xy(xx-w/2,yy-h/2),xy(xx+w/2,yy-h/2),xy(xx+w/2,yy+h/2),xy(xx-w/2,yy+h/2)],None,INK,1.1)
  if u.ref.startswith(('D','U','J','Y')) or u.pkg=='RAD65':
   k=u.pads[0];v.circle(*xy(k.x,k.y),p*.17,RED)
  v.c.saveState();v.c.translate(X,v.h-Y)
  rot=h>w and u.pkg in ('0603','0805','1210')
  if rot:v.c.rotate(90)
  sz=10 if u.pkg=='TP' else 11 if u.pkg in ('0603','0805') else 15
  wid=pdfmetrics.stringWidth(u.ref,'mb',sz);v.c.setFillColor(HexColor('#ffffff'))
  v.c.rect(-wid/2-.9,-sz*.5,wid+1.8,sz*.98,fill=1,stroke=0);v.c.setFillColor(HexColor(INK));v.c.setFont('mb',sz)
  v.c.drawCentredString(0,-.32*sz,u.ref);v.c.restoreState()
 if main:
  v.t(126,159,'原点   (0, 0)     → X            ↓ Y',15,BLUE,'b')
  v.t(1250,159,'红点标识 1 脚。位置图不按 1:1 打印。',14,GRAY,'cn','r')
  for i,(title,t1,t2) in enumerate([('J1  /  六芯','1、2 为 BUS24，3 为 CANL，4 为 CANH。','5、6 为 GND。看焊盘号，勿依赖线色。'),
          ('J2  /  舵机','1 地，2 为 JR6，3 为信号。','确认插头方向和 3.3 V 控制电平。'),
          ('J3  /  编码器','同号接 B 板 J1。J4 只供下载调试。','J4.4 是 NRST，禁止套用原调试线。')]):
   x=80+420*i;v.t(x,772,title,18,BLUE,'b');v.t(x,813,t1,14);v.t(x,839,t2,14)
 else:
  for i,(title,body) in enumerate([('读数方向','朝向传感器正面。1 脚为方焊盘。J1 两排分别从左至右编号 1～3、4～6。'),
          ('传感器位置','芯片中心为 (8, 8) mm，安装孔中心为 (2, 2)、(14, 2)、(14, 14)、(2, 14)。'),
          ('标定','中心误差上限按 0.3 mm 复核。检查整段开合，不能经过磁角度零点。')]):
   yy=213+i*116;v.t(490,yy,title,19,BLUE,'b');v.t(490,yy+42,body,16)
  for i,(pin,gpio) in enumerate([('3V3','3.3 V'),('CS_N','PA15'),('SCK','PB3'),('GND','GND'),('MOSI','PB5'),('SDO','PB4')]):
   X=505+(i%3)*250;Y=629+95*(i//3)
   v.t(X,Y,str(i+1),27,RED,'mb');v.t(X+43,Y,pin,19,INK,'mb');v.t(X+43,Y+30,gpio,15,GRAY,'mono')
  v.t(493,824,'板 B 只采集磁角度，电流检测与主控在板 A。',16,BLUE,'b')
 v.pagefoot('图示元件位置与名义封装。实际板厂工艺、配套接插件和钢网需另行核验。')
 v.end()
def pdf():
 fonts();p=BASE/'output/docs/GV5-electrical.pdf';v=Paper(p)
 for k in 'AB':
  b=loaded(k)
  for sheet in pages(b):draw_sheet(v,sheet,b)
  pcbpage(v,b)
 v.save()
 with fitz.open(p) as doc:
  for i,page in enumerate(doc):
   assert len(page.get_text())>100
   page.get_pixmap(matrix=fitz.Matrix(.84,.84)).save(str(BASE/f'work/electrical-{i+1}.png'))
 print('pages',i+1)
if __name__=='__main__':pdf()
