"""Local-only deliverable and path audit. Does not open any device."""
from pathlib import Path
import hashlib,re,json,fitz,zipfile,csv,struct
from collections import Counter
import numpy as np
from PIL import Image
R=Path(__file__).resolve().parents[1];O=R/'output'
def read(key):return json.loads((R/'reports'/key).read_text('utf8'))
def digest(f):
 h=hashlib.sha256()
 with f.open('rb') as a:
  for q in iter(lambda:a.read(1024*1024),b''):h.update(q)
 return h.hexdigest()
def check_mesh(f):
 # Two oppositely oriented triangles per shared edge.
 data=f.read_bytes();n=struct.unpack_from('<I',data,80)[0]
 assert len(data)==84+50*n and n>3,f
 q=np.ndarray(shape=(n,3,3),dtype='<f4',buffer=data,offset=96,strides=(50,12,4))
 assert np.isfinite(q).all()
 edges=Counter()
 for a,b,c in q:
  x,y,z=[tuple(p)for p in (a,b,c)]
  for a,b in ((x,y),(y,z),(z,x)):edges[(a,b)]+=1
 bad=sum(1 for(a,b),v in edges.items()if a==b or v!=1 or edges[(b,a)]!=1)
 assert bad==0,(f,bad)
 return n
def run():
 files=sorted(f for f in O.rglob('*')if f.is_file() and f.name!='文件核对表.csv')
 bad=[];print('count',len(files))
 assert not any(f.suffix.lower()=='.zip'for f in files)
 assert all(f.stat().st_size for f in files)
 totals=Counter(f.suffix.lower()for f in files)
 for p in [R/'README.md',R/'firmware/PROTOCOL.md',R/'docs/复核与试装.md',R/'electronics/README.md']:
  for a in re.findall(r'\]\(([^)]+)\)',p.read_text('utf8')):
   a=a.strip('<>')
   if a.startswith(('https://','http://','#')):continue
   if not(p.parent/a).exists():bad.append((str(p),a))
 if bad:print('MISSING',bad)
 assert not bad
 for f in files:
  if f.suffix.lower()=='.png':
   with Image.open(f) as q:q.verify()
  if f.suffix.lower()=='.pdf':
   with fitz.open(f) as doc:
    assert len(doc)==(6 if '电气图' in f.name else 16)
    for page in doc:
     q=page.get_pixmap(matrix=fitz.Matrix(.25,.25))
     assert np.frombuffer(q.samples,'u1').std()>6
  if f.suffix.lower()=='.stl':check_mesh(f)
  if f.suffix.lower()=='.step':
   with f.open('rb')as a:
    assert b'ISO-10303-21' in a.read(32)
    a.seek(-200,2);assert b'END-ISO-10303-21'in a.read()
  if f.suffix.lower()=='.csv':
   with f.open('r',encoding='utf-8-sig')as stream:
    rows=list(csv.reader(stream))
    assert rows and all(len(t)==len(rows[0])for t in rows),(f,len(rows))
 for k in 'AB':
  a=read('arm-'+k+'-controller.json')
  assert a['components']['arm']==176 and a['anchors']['S01-Vented-tray'][0]<-32.66,a
  assert (O/k/a['file']).is_file()
  assert all(q['passed'] for q in read('assembly'+k+'.json'))
  for q in read('parts'+k+'.json').values():assert q['step_readback'] and not q['mesh']['bad_directed_edges']
  assert not any(any(int(g)>0 for g,hit in series)for series in read('fov.json')[k]['blocked_or_out'].values())
  assert read('camera-install.json')[k]['hand']['passed']
  assert read('S62-mechanical.json')[k]['new_additional_overlap_mm3']==0
  assert not read('S62-mechanical.json')[k]['S01-Vented-tray']['mesh']['bad_directed_edges']
  assert read('S62-mechanical.json')[k]['endcap']['passed']
  assert not read('build-S62-F103-'+k+'-off.json')['actuation_permitted']
 assert not read('copper.json')[0]['violations']
 assert all(t['pcb_strict'] and t['pads']==292 for t in read('native-eda.json'))
 assert all(not q['intersections'] for q in read('arm-clearance.json').values())
 ts=read('viewer-test.json')
 assert not ts['errors'] and ts['webgl']['orientation']>10 and all(ts[k]['mobile_ok'] and ts[k]['drag']>10 for k in ('webgl','frames'))
 assert read('firmware-tests.json')['PC_mock']
 assert read('tooth-sweep.json')['checked']==3301
 with (O/'文件核对表.csv').open('w',encoding='utf-8-sig',newline='')as r:
  w=csv.writer(r);w.writerow(['相对路径','字节','SHA256'])
  for f in files:w.writerow([f.relative_to(O).as_posix(),f.stat().st_size,digest(f)])
 q={'files_excluding_manifest':len(files),'types':dict(totals),'bytes':sum(f.stat().st_size for f in files),'broken_local_links':bad,'review_only':True}
 (R/'reports/final.json').write_text(json.dumps(q,ensure_ascii=False,indent=2),encoding='utf8')
 print('PASS',q)
if __name__=='__main__':run()
