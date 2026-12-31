from gv4 import *
import render
def view(p,out,eye=(1,-1.75,1.1),up=(0,0,1),size=(1100,920),zoom=1.17,edges=True):
 render.render([(s,clr) for s,clr in p.values()],str(OUT/out),views=('gv4',),size=size,bg=(.95,.965,.975),edges=edges,zoom=zoom,custom_views={'gv4':(eye,up)})
if __name__=='__main__':
 p=items(45)
 view(p,'draft.png')
 view({n:v for n,v in p.items() if n.startswith(('06','07','08','REF-Roll','REF-Wash','REF-25'))},'draft_kin.png',(.06,-.23,-1),(0,1,0))
