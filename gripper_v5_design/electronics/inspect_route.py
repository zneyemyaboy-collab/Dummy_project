from design import *
from layout_check import *
from PIL import Image,ImageDraw,ImageFont
def loaded(tag):
 b=controller() if tag=='A' else pickup()
 data=json.loads((OUT/tag/'design.json').read_text(encoding='utf8'))
 b.route=data['traces'];b.vias=data['vias']
 return b
def render(b,filename,bounds=None,k=30,layer=0,annotate=True,weights=False):
 x0,y0,X,Y=bounds or (0,0,b.w,b.h)
 im=Image.new('RGB',(round((X-x0)*k),round((Y-y0)*k)),'#edf1f3')
 d=ImageDraw.Draw(im)
 f=ImageFont.truetype("C:/Windows/Fonts/consola.ttf",max(10,round(.41*k)))
 def xy(x,y):return (round((x-x0)*k),round((y-y0)*k))
 def fill(poly,col,ol=None):d.polygon([xy(x,y) for x,y in poly.exterior.coords],fill=col,outline=ol)
 fill(Polygon(b.outline),'#0b343b','#57706d')
 def color(n):return {I:'#d45a4a','BUS24':'#e76756',S:'#ff8467',R:'#e7c049',G:'#80a4a1',V:'#79d388','CANH':'#86b5ff','CANL':'#e199ff','OSCIN':'#e38bc3','OSCOUT':'#d887ff',N:'#555a66'}.get(n,'#e3cf9b')
 for t in b.route:
  if t['l']!=layer:continue
  d.line([xy(x,y) for x,y in t['pts']],color(t['net']),max(1,round(k*t['w'])),joint='curve')
  for x,y in t['pts']:
   r=t['w']/2;d.ellipse([xy(x-r,y-r),xy(x+r,y+r)],fill=color(t['net']))
 for u in b.parts.values():
  for p in u.pads:
   if layer and not p.drill:continue
   fill(padshape(p),color(p.net),'#eedbc4')
   x,y,r=p.x,p.y,p.drill/2
   if r:d.ellipse([xy(x-r,y-r),xy(x+r,y+r)],fill='#081318' if p.kind!='npth' else '#edf1f3')
   if annotate and k>30 and p.net:d.text(xy(x,y),p.net[:4],font=f,fill='black',anchor='mm')
  if annotate and not layer:
   fill(rect(*u.body[:4]),None,'#55878d')
   d.text(xy(u.x,u.y),u.ref,font=f,fill='#ffffff',anchor='mm',stroke_width=1,stroke_fill='#17393d')
 for v in b.vias:
  x,y,r=v['x'],v['y'],v['d']/2
  d.ellipse([xy(x-r,y-r),xy(x+r,y+r)],fill=color(v['net']),outline='#e9e3ce')
  r=v['hole']/2;d.ellipse([xy(x-r,y-r),xy(x+r,y+r)],fill='#12252f')
 im.save(filename)
if __name__=='__main__':
 b=loaded('A')
 for i,(x,y) in enumerate([(36,14),(55.5,24)]):render(b,BASE/f'work/view{i}.png',(x-9,y-8,x+9,y+8),55)
 render(b,BASE/'work/whole.png',k=20)
