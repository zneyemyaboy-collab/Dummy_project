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
 txt(80,53,'DUMMY   /   V2       +       BCAN',26,red,True,True)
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
