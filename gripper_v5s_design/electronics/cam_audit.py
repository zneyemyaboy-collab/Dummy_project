"""Check the actual exported top paste, drills and flying probe data. This is NOT a fabrication release."""
import zipfile,collections,math,json,re,hashlib
from pathlib import Path
from design import *
from inspect_route import loaded
def drill(text):
 d={};r=[];num=0
 for s in text.splitlines():
  if s.startswith('T') and 'C' in s:
   k,t=s.split('C');d[k]=float(t)
  elif s in d:num=d[s]
  elif s.startswith('X'):
   a,b=s[1:].split('Y')
   r.append(tuple(round(v,3) for v in (float(a),-float(b),num)))
 return sorted(r)
def stencil(art):
 ap={};q=[];tool=None
 for l in art.splitlines():
  if l.startswith('%ADD'):
   m=re.match(r'%ADD(\d+)([A-Za-z]+),([0-9.X]+)\*%',l)
   if m:ap[int(m[1])]=[float(i) for i in m[3].split('X')]
  elif l.startswith('G54D'):tool=int(l[4:].strip('*'))
  elif l.endswith('D03*'):
   x,y=re.search('X(-?[0-9]+)Y(-?[0-9]+)D03',l).groups()
   q.append((round(int(x)*1e-6,3),round(-int(y)*1e-6,3),*ap[tool]))
 return q
from population import *
def check(k):
 b=loaded("A")
 cam=BASE/'work'/'s62-audit.cam'
 z=zipfile.ZipFile(cam)
 assert z.testzip() is None
 fp=json.loads(z.read('FlyingProbeTesting.json'))
 pins={x[1]:x for x in fp['pins']['rows']}
 padct=0;cx=[];wanted=[];pht=[];nh=[]
 mask=[]
 for id,p in b.pads():
  if p.kind=='npth':nh.append((p.x,p.y,p.drill));continue
  if p.drill:pht.append((p.x,p.y,p.drill))
  ref,key=id.split('.')
  q=pins[ref+'_'+key]
  assert q[6]==p.net or (not p.net and q[6].startswith('NET_')),(id,q,p.net)
  delta=math.dist((q[2]*.0254,-q[3]*.0254),(p.x,p.y))
  cx.append(delta);padct+=1
 vias=[(v['x'],v['y'],v['hole']) for v in b.vias]
 assert max(cx)<.006,max(cx)
 def match_drills(expected,file):
  measured=drill(z.read(file).decode('ascii','ignore'))
  assert len(measured)==len(expected),(len(measured),len(expected))
  for pos in expected:assert min(math.dist(pos,p) for p in measured)<.005,(file,pos)
 match_drills(vias+pht,'Drill_PTH_Through.DRL')
 match_drills(vias,'Drill_PTH_Through_Via.DRL')

 assert not nh
 raw=stencil(z.read('Gerber_TopPasteMaskLayer.GTP').decode('utf8'))
 bom(b,k)
 wanted=paste_map(k,b)
 actual=stencil(stencil_file(k,b).read_text('ascii'))
 assert len(actual)==len(wanted)
 for x,y,w,h,label in wanted:
  row=next(q for q in actual if math.dist((x,y),q[:2])<.003)
  assert len(row)==4 and abs(row[2]-w)<.002 and abs(row[3]-h)<.002
  assert min(math.dist((x,y),q[:2])for q in raw)<.004,(label,x,y)
 n=json.loads((BASE/'work/s62-postsync.json').read_text('utf8'))
 assert n['saved'] and n['check'] and not n['drc']
 native={a['props']['Designator']:a for a in n['net']['components'].values()}
 for pad,u in b.pads():
  key=pad.split('.')[0]
  assert (native[key]['pinInfoMap'][u.num].get('net') or '')==u.net
 import sqlite3
 project=OUT/'S62/GV5S-S62-R1.eprj2'
 with sqlite3.connect(project.as_uri()+'?mode=ro',uri=True) as db:assert db.execute('PRAGMA integrity_check').fetchone()[0]=='ok'
 assert zipfile.ZipFile(OUT/'S62/GV5S-S62-R1.epro2').testzip() is None
 return {'assembly':k,'pcb_strict':n['check'],'sch_messages':json.loads((BASE/'work/sch62drc.json').read_text('utf8'))['m'],'component_count':len(native),'pads':padct,'max_pin_delta_mm':round(max(cx),6),'through_vias':len(vias),'through_pins':len(pht),'default_paste':len(raw),'paste_reference':len(actual),'DNP':sorted(dnp(k)),'sha256_native':hashlib.sha256(project.read_bytes()).hexdigest()}
if __name__=='__main__':
 r=[check(k) for k in 'AB'];print(r)
 (BASE/'reports/native-eda.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8')
