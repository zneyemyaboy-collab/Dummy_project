from gv4 import *
import render
def view(p,out,eye=(1,-1.75,1.1),up=(0,0,1),size=(1100,920),zoom=1.17,edges=True):
 render.render([(s,clr) for s,clr in p.values()],str(OUT/out),views=('gv4',),size=size,bg=(.95,.965,.975),edges=edges,zoom=zoom,custom_views={'gv4':(eye,up)})
if __name__=='__main__':
 p=items(33)
 for n,(s,col) in p.items():
  print(n,round(s.Volume(),2),s.isValid(),len(s.Solids()))
 view({k:v for k,v in p.items() if k!='01-IndexSpacer'},'proto.png',size=(850,825))
 print(check(p))
