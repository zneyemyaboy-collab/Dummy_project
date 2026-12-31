from PIL import Image,ImageDraw,ImageFont
from pathlib import Path
work=Path(__file__).parent
im=Image.new('RGB',(2220,1920),'white')
d=ImageDraw.Draw(im)
ink='#162a3b'; grey='#52697a'; pale='#b1c2cf'; red='#bd1e29';blue='#086e8d'
def txt(x,y,t,sz=30,c=ink,b=False,a='lm'):
 f=ImageFont.truetype('C:/Windows/Fonts/msyh'+('bd' if b else '')+'.ttc',sz)
 d.text((x,y),t,c,f,anchor=a)
def line(x,y,a,b,c=pale,w=2):d.line((x,y,a,b),fill=c,width=w)
def hdim(x1,x2,y,ext,label):
 for x,j in [(x1,1),(x2,-1)]:
  line(x,ext,x,y+(-12 if y<ext else 12),blue)
  d.polygon([(x,y),(x+j*17,y-6),(x+j*17,y+6)],fill=blue)
 line(x1,y,x2,y,blue,2)
 txt((x1+x2)/2,y-29,label,30,blue,True,'mm')
def place(name,x,y,k):
 a=Image.open(work/(name+'.png')).convert('RGB')
 w,h=round(a.width*k),round(a.height*k)
 im.paste(a.resize((w,h),Image.Resampling.LANCZOS),(x-w//2,y-h//2))
place('front',535,810,.5);place('left',1220,810,.5);place('top',535,1612,.5);place('iso',1830,648,.51)
txt(72,72,'GV4S',65,red,True)
txt(298,73,'窄身平行夹爪   /   装配三视图',48,ink,True)
txt(2145,72,'DUMMY–B    /    机械评审    ·    单位 mm',29,grey,False,'rm')
line(72,140,2148,140,ink,3)
for x,t in [(138,'01    主视图'),(1000,'02    左视图'),(1570,'04    轴测示意')]:txt(x,200,t,31,ink,True)
txt(138,1385,'03    俯视图',31,ink,True)
hdim(460,610,239,299,'25')
hdim(157.6,912.4,564,647,'125.8')
hdim(1056.8,1383.2,545,673,'')
txt(1108,512,'54.4',30,blue,True,'mm')
line(1165,545,1275,545,'#effaff')
z0=1110;tip=286.8
for y,start,j in [(tip,401,1),(z0,328,-1)]:
 line(86,y,start,y,blue)
 d.polygon([(99,y),(93,y+j*18),(105,y+j*18)],fill=blue)
line(99,tip,99,661,blue);line(99,734,99,z0,blue)
txt(99,697,'137.2',30,blue,True,'mm')
txt(99,1148,'输出面',25,blue,True)

line(1500,200,1500,1335)
txt(1570,1040,'中置座宽 83，导轨桥宽 125.8。',31,ink,True)
txt(1570,1105,'主视图标注的 137.2 从谐波减速器',29,grey)
txt(1570,1152,'输出面量至指尖，不含减速器。',29,grey)
txt(1570,1235,'图示开口 25，设计范围 0–66。',29,grey)
txt(1570,1282,'开度取两片指垫内表面的间距。',29,grey)
line(1000,1383,2148,1383)
txt(1000,1445,'换装基准',36,ink,True)
for i,(label,val,note) in enumerate([('腕心至指垫中心','210.6','工具中心点（TCP）初值'),('腕心至指尖','232.8','用于检查桌面与相机间隙'),('J6 定位件厚度','5.6','需按实购 Mini8 输入端复核')]):
 y=1535+96*i;txt(1000,y,label,30,grey);txt(1500,y,val,37,blue,True,'rm');txt(1585,y,note,30,ink)
line(72,1824,2148,1824,ink,3)
txt(72,1867,'GV4S-module-25.step    /    第一角法    /    三视图同尺度，轴测图另缩放',26,grey)
txt(2146,1867,'名义尺寸，未经实物试配，仅供评审',27,red,True,'rm')
im.save('review/GV4S-views.png')
im.resize((1110,960),Image.Resampling.LANCZOS).save(work/'check.png')

