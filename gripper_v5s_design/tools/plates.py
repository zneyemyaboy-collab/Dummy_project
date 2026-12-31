from scene import *
from fov import project,targets
grey='#f5f6f6';ink='#141b21';muted='#52616a';line='#cad0d3';red='#cc3434';mint='#197065'
@lru_cache(None)
def font(s,b=False,mono=False):
 n='consolab.ttf' if mono and b else 'consola.ttf' if mono else 'msyhbd.ttc' if b else 'msyh.ttc'
 return ImageFont.truetype('C:/Windows/Fonts/'+n,s)
def setup(w,h,title,sub,pag='01'):
 global im,d
 im=Image.new('RGB',(w,h),grey);d=ImageDraw.Draw(im)
 txt(80,53,'DUMMY   /   V2       +       GV5S',26,red,True,True)
 txt(w-78,53,'M I N I 8    /    5 0        •        '+pag,25,muted,True,True,'rm')
 txt(76,134,title,57,ink,True)
 txt(80,212,sub,28,muted)
 rule(78,270,w-78,270)
def txt(x,y,s,z=26,c=ink,b=False,m=False,a='lm'):
 d.text((int(x),int(y)),str(s),c,font=font(z,b,m),anchor=a)
def rule(x,y,X,Y,c=line,l=2):d.line([(x,y),(X,Y)],c,l)
def cut(im2,x,y):im.paste(im2,(int(x-im2.width/2),int(y-im2.height/2)),im2)
def save(n):
 im.save(OUT/(n+'.png'),compress_level=5)
 im.resize((1140,int(1140*im.height/im.width)),Image.Resampling.LANCZOS).save(WORK/(n+'.jpg'),quality=90)
 print(n,flush=True)
def overview():
 setup(2180,1520,'两套夹爪，同一只手腕','开度均为 33 mm，图中两款以相同比例显示。长度自原 J6 端面起算，含定位垫和新增谐波，未装相机。')
 for k,c,title,subtitle in [('A',572,'单舵机平行连杆','掌宽 58.3 mm   ·   最厚 39.6 mm'),('B',1606,'28 步进同轴版','横轨 108 mm   ·   最厚 33.2 mm')]:
  txt(c-436,339,k,48,red,True,True);txt(c-372,336,title,39,ink,True)
  txt(c-371,395,subtitle,26,muted)
  snap=render(scene(k),size=(988,912),scale=6.12,cent=(0,0,33.),eye=(.74,-1.69,.71),aa=2)
  cut(snap,c,881)
  top='最长 136.1 mm' if k=='A' else '全程 141.25 mm'
  txt(c-372,1370,top,35,ink,True)
  txt(c-372,1430,'收拢时轮廓更窄，开合时指尖前后移动 6.4 mm。' if k=='A' else '保留正中导轨，电机外侧无笼架，指尖深度固定。',25,muted)
 rule(1090,306,1090,1456)
 save('AB-同尺度对比')
def bshort():
 setup(2000,1420,'同轴版 B 缩短了 22.65 mm','同为 28 步进、66 mm 净开度。两幅侧视图按原 J6 端面和轴线对齐，未装相机。','02')
 # x on screen corresponds to physical Z. Use a true lateral orthographic view.
 base=342;u=9.10
 for k,cy,tip,name in [('long',543,163.9,'初稿'),('B',1037,141.25,'同轴 B')]:
  span=tip*u
  txt(80,cy-36,name,40,red if k=='B' else muted,True)
  txt(80,cy+37,('141.25' if k=='B' else '163.9')+' mm',30,ink,True,True)
  a=render(scene(k),size=(1630,404),scale=u,cent=(0,0,48.9),eye=(-1,0,0),up=(0,1,0),aa=2)
  cut(a,base+82*u,cy)
  y=cy-207
  for x in [base,base+span]:rule(x,y-13,x,cy-97,muted,2)
  rule(base,y,base+span,y,muted,2)
  for x in [base,base+span]:rule(x-6,y+8,x+6,y-8,muted)
  label=str(tip)+' mm'
  d.rectangle([base+span/2-86,y-25,base+span/2+86,y+23],fill=grey)
  txt(base+span/2,y,label,29,ink,True,True,'mm')
  for x in np.arange(base-21,base+span+32,27):rule(x,cy,x+10,cy,'#939fa6',1)
 for y in range(301,1215,24):rule(base,y,base,y+10,'#74828e',1)
 rule(base+141.25*u,830,base+163.9*u,830,red,4)
 for x in (base+141.25*u,base+163.9*u):rule(x,813,x,847,red,3)
 txt(base+152.58*u,881,'−22.65 mm',33,red,True,True,'mm')
 rule(78,1270,1922,1270)
 txt(80,1337,'轴向尺寸变化',28,ink,True)
 txt(350,1337,'尾部少 7 mm，传动与导轨少 7.15 mm，夹指少 8.5 mm。电机两侧无笼架。',27,muted)
 save('B-同轴版侧视')
def camera():
 setup(2180,1440,'从腕部相机看向指尖','按原有 400 × 240 内参投影。从工具轴向内，A 为 47°，B 为 44°。画面为 CAD 仿真。','03')
 for j,g in enumerate([0,33,66]):txt(511+626*j,332,str(g)+' mm',34,ink,True,True,'mm')
 for i,k in enumerate('AB'):
  y=385+i*417
  txt(87,y+142,k,60,red,True,True)
  txt(80,y+211,'舵机'if k=='A' else '步进',27,muted)
  for j,g in enumerate([0,33,66]):
   t=y+2; x=215+j*626
   a=render(scene(k,g),size=(590,354),aa=2,lens=ANGLE[k])
   d.rectangle([x,t,x+590,t+354],fill='#dee4e7')
   # fine projected center markers in the free grip lane
   im.paste(a,(x,t),a)
   if g:
    p=project([targets(k,g)['mouth']],ANGLE[k])[0]
    u=x+(p[0]+.5)*590/400;v=t+(p[1]+.5)*354/240
    for h in [-1,1]:
     rule(u+4*h,v,u+15*h,v,red,2);rule(u,v+h*4,u,v+h*15,red,2)
    d.ellipse([u-2,v-2,u+2,v+2],fill=red)
 rule(78,1216,2102,1216)
 txt(81,1285,'红色十字表示当前开度下的夹持中心。合拢时，指垫会挡住接触线。',30,ink,True)
 txt(81,1355,'检查涵盖每毫米开度下的空爪。工件、线束和实际镜头偏差会改变画面，640 × 480 模式需重新标定。',26,muted)
 save('K230-镜头视角')
def mounted():
 setup(2180,1450,'K230 腕部支架','共用 48 × 33 mm 内孔安装位。左右支耳可调 40° 至 54°，锁紧前对准夹持中心。','04')
 for i,k in enumerate('AB'):
  c=563+i*1055;txt(c-439,349,k+'  /  '+('舵机底座'if k=='A' else '步进底座'),36,ink,True)
  s=render(scene(k,33,True),size=(979,886),scale=5.42,cent=(0,-24,22),eye=(1.48,1.,.62),aa=2)
  cut(s,c,821)
  txt(c-438,1316,'K02-'+k,34,red,True,True)
  txt(c-300,1313,'使用前护盖的两颗长螺钉'if k=='A' else '使用法兰前侧的两颗螺钉',27,muted)
 rule(1090,307,1090,1366)
 save('K230-双支架')
if __name__=='__main__':
 for n in sys.argv[1:] or ['overview','bshort','camera','mounted']:globals()[n]()
