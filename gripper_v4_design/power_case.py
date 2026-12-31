"""Optional FIXED base-side low-voltage fit model. Not for mains, safety switching or unattended use.
Assumed module interface: 51 x 26 PCB, four M2.5 clearance holes on 44 x 19, component height 17.
Replace measured board parameters BEFORE slicing; not a supplied PCB design."""
from build import *
from look import view
L,W,DX,DY=51.,26.,44.,19.
def parts():
 assert 28<=L<=59 and 18<=W<=32 and 5<=L-DX<=13 and 5<=W-DY<=12
 bp=four(DX/2,DY/2);lid=four(38.5,18.5)
 shell=cut(box(-44,44,-24,24,0,32,4),box(-41.5,41.5,-21.5,21.5,3,33,2))
 shell=fuse(shell,*[cyl(4.3,2,32,x,y) for x,y in lid],*[cyl(3,2,8,x,y) for x,y in bp])
 for s in [-1,1]:
  shell=fuse(shell,box(-30,30,*sorted([s*21.5,s*34]),0,3,2.4))
  shell=cut(shell,*[slot(x,s*29,-1,4.6,13,4,0) for x in [-17,17]])
  # two small strap pairs at each end, to secure cables separately from solder joints
  shell=cut(shell,*[slot(34*s,y,-1,2.5,6,4,0) for y in (-6,6)])
  shell=cut(shell,box(*sorted([41*s,45*s]),-5.5,5.5,10,33))
 shell=cut(shell,*insert_holes(bp,1.03,2.5,9),*insert_holes(lid,2.05,25,33))
 cap=cut(box(-44,44,-24,24,32,35,4),*insert_holes(lid,1.75,31,36))
 cap=cut(cap,*[slot(x,0,31,2.7,27,36,70) for x in range(-26,27,6)])
 pcb=cut(box(-L/2,L/2,-W/2,W/2,8,9.6,1),*insert_holes(bp,1.48,7,11))
 zone=box(-L/2+6,L/2-6,-W/2+.5,W/2-.5,9.6,26.6,.8)
 return {'LV01-Base':(shell,onyx),'LV02-Cover':(cap,ruby),'REF-PCB':(pcb,green),'REF-keepout':(zone,alloy)}
if __name__=='__main__':
 root=OUT/'fixed-low-voltage';root.mkdir(exist_ok=True)
 p=parts();print('case overlaps',check(p));assert not check(p)
 export(p,root/'LV-fit-model.step')
 for name,(s,col) in p.items():
  if name.startswith('REF'):continue
  assert s.isValid() and len(s.Solids())==1
  s.exportStep(str(root/(name+'.step'))); f=root/(name+'.stl')
  shift(s,0,0,-s.BoundingBox().zmin).exportStl(str(f),tolerance=.02,angularTolerance=.1,relative=False)
  assert meshcheck(f)[1]==0
 view({n:(shift(s,0,0,23 if n.startswith('LV02') else 0),clr) for n,(s,clr) in p.items()},'base-power.png',(.75,-1.2,.85),size=(830,680),zoom=1.15)
