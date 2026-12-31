from tray import *
def run():
 r={}
 for k in 'BA':
  m=posed(k)
  qa=check(k,m)
  record=[]
  for j,idx in enumerate([131,133,134,132]):
   motor=read(106)
   oldpart=read(idx)
   bolt=m[f'HS-35-{j}'][0]
   orig=overlap(oldpart,motor)
   new=overlap(bolt,motor)
   added=overlap(cut(bolt,oldpart),motor)
   print(k,j,round(orig,3),round(new,3),round(added,3),flush=True)
   record.append([idx,round(orig,5),round(new,5),round(added,5)])
  qa['old_screw_motor_mm3_then_new_then_increment']=record
  qa['new_additional_overlap_mm3']=sum(t[-1] for t in record)+sum(t[-1] for t in qa['hits'] if t[0]!='106' or not t[1].startswith('HS-35-'))
  assert qa['new_additional_overlap_mm3']<.001
  qa['carrier_screw_protrusion_vs_source_mm']=-1.50
  r[k]=qa
  write('S62-mechanical.json',r)
  # Driver lid coordinate and moving forearm are not part of the rotating hand.
  if k=='B':
   mesh('mount',m)
  else:mesh('mountA',m)
  ex=OUT/'pcb'/'S62'
  qa['endcap']=assembly(m,ex/f'S62-{k}-installed.step','S62-'+k+'-controller')
  x=mount(k)
  qa['board']=assembly({n:v for n,v in x.items()if n.startswith(('EC-','S62-'))},ex/f'S62-{k}-board.step','S62-'+k+'-PCBA')
  # Separate local insert to inspect in the actual arm datum frame. J5 only, with the indicated four replaced screws.
  j5={f'OEM-{n}':(read(n),graphite if int(n) in [118,119,105,106,130] else scarlet if int(n)==100 else steel)
      for n,(name,b) in stem().items() if 'J5:' in name and int(n) not in FIX}
  # Include here only a representative pose, A and B have the same external dimensions.
  if k=='B':qa['j5']=assembly({**j5,**m},ex/'S62-J5-fit.step','J5-S62-pilot')
  for n,s in [('S01-Vented-tray',tray()),('S02-Shoulder',shoulder(0.,0.))]:
   qa[n]=stepcheck(s,ex/(n+'.step'))
   if n.startswith('S01'):
    qa[n]['mesh']=stl(s,ex/(n+'.stl'))
    assert qa[n]['mesh']['bad_directed_edges']==0
  write('S62-mechanical.json',r)
if __name__=='__main__':run()
