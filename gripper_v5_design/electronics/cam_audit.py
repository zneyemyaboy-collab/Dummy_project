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
def check(k):
 b=loaded(k)
 cam=BASE/'work'/('A2-review.cam' if k=='A' else 'B-review.cam')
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
  if p.drill or ref.startswith('TP') or 'DNP' in b.parts[ref].val:continue
  side=.4 if k=='A' and id in ('U4.9','U5.25') else 0
  wanted.append((round(p.x,3),round(p.y,3),p.w-side,p.h-side))
 vias=[(v['x'],v['y'],v['hole']) for v in b.vias]
 assert max(cx)<.006,max(cx)
 def match_drills(expected,file):
  measured=drill(z.read(file).decode('ascii','ignore'))
  assert len(measured)==len(expected),(len(measured),len(expected))
  for pos in expected:assert min(math.dist(pos,p) for p in measured)<.005,(file,pos)
 match_drills(vias+pht,'Drill_PTH_Through.DRL')
 match_drills(vias,'Drill_PTH_Through_Via.DRL')
 match_drills(nh,'Drill_NPTH_Through.DRL')
 data=z.read('Gerber_TopPasteMaskLayer.GTP')
 art=data.decode('utf8');actual=stencil(art)
 assert not art.count('G36*') and len(actual)==len(wanted),(len(actual),len(wanted))
 for x,y,w,h in wanted:
  a=next(a for a in actual if math.dist((x,y),a[:2])<.003)
  assert len(a)==4 and max(abs(w-a[2]),abs(h-a[3]))<.004,(a,w,h)
 dest=OUT/k/('GV5-'+k+'-R1c-TopPaste.GTP')
 dest.write_bytes(data)
 # Never release manufacturing files automatically; keep single reviewed stencil layer for comparison.
 x=json.loads((BASE/f'work/drc{k}reopen.json').read_text(encoding='utf8'))
 assert x['pass'] and not x['issues']
 sch=json.loads((BASE/('work/drcAschfinal.json' if k=='A' else 'work/drcBschfinal.json')).read_text(encoding='utf8'))
 meta=dict(project=x['project'],native_strict_pcb=x['pass'],schematic_messages=sch['issues'],pins=padct,
    max_native_pin_delta_mm=round(max(cx),6),via_count=len(vias),pth=len(pht),npth=len(nh),matched_paste_windows=len(actual),
    paste_sha256=hashlib.sha256(data).hexdigest(),paste_rule=('Use the separate 237-aperture stencil, not the default client export.' if k=='A' else '16 openings'),
    pcb_archive_sha256=hashlib.sha256((OUT/k/(x['project']+'.eprj2')).read_bytes()).hexdigest())
 print(meta);return meta
if __name__=='__main__':
 r={k:check(k) for k in 'AB'}
 (BASE/'reports/native-eda.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8')
