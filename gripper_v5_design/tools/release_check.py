"""Check project artifacts, masks, connections, firmware and relative links without accessing any device."""
from pathlib import Path
import csv,json,struct,sqlite3,zipfile,re,hashlib,collections,sys
import fitz
import numpy as np
from html.parser import HTMLParser
from urllib.parse import unquote
from PIL import Image
root=Path(__file__).resolve().parents[1];out=root/'output'
def read(name):return json.loads((root/'reports'/(name+'.json')).read_text(encoding='utf-8'))
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
if not __debug__:raise RuntimeError('Assertions required')
links=set()
def link(p,s):
 s=unquote(s.strip('<>').split('#')[0])
 if not s or s.startswith(('http:','https:','data:')):return
 q=(p.parent/s).resolve()
 assert q.exists() and root in q.parents or q==root,(q,p)
 links.add(str(q.relative_to(root)))
for p in root.rglob('*.md'):
 if 'work' in p.relative_to(root).parts:continue
 for rel in re.findall(r'\[[^\]]*\]\(([^)]+)\)',p.read_text(encoding='utf8')):link(p,rel)
class Local(HTMLParser):
 def handle_starttag(self,tag,attrs):
  for k,s in attrs:
   if k in ('href','src'):link(self.file,s)
for p in out.glob('*.html'):
 parser=Local();parser.file=p
 parser.feed(p.read_text(encoding='utf-8'))
pdf={}
for filename,n in [('GV5-review',12),('GV5-electrical',8)]:
 with fitz.open(out/'docs'/(filename+'.pdf')) as d:
  assert len(d)==n
  for i,pg in enumerate(d):
   assert len(pg.get_text())>90
   for a,b,c,e,*_ in pg.get_text('words'):
    assert a>=-1 and b>=-1 and c<=pg.rect.width+1 and e<=pg.rect.height+1,(filename,i,a,b,c,e)
  pdf[filename]=len(d)
for p in out.rglob('*.png'):Image.open(p).verify()
cad={};step=read('parts')
for p in list(out.glob('stl/*.stl'))+list(out.glob('fit/*.stl')):
 d=p.read_bytes()
 m=struct.unpack_from('<I',d,80)[0]
 assert len(d)==84+50*m
 a=np.frombuffer(d[84:],dtype=[('normal','<3f'),('points','<9f'),('attr','u2')])
 x=a['points'].reshape(-1,3,3).astype('float64')
 X=x.reshape(-1,3)
 edges=collections.Counter()
 for q in x:
  a,b,c=map(tuple,q)
  edges[(a,b)]+=1;edges[(b,c)]+=1;edges[(c,a)]+=1
 assert all(count==1 and a!=b and edges[(b,a)]==1 for (a,b),count in edges.items())
 v=np.cross(x[:,1]-x[:,0],x[:,2]-x[:,0])
 signed=(x[:,0]*v).sum()/6
 area=np.linalg.norm(v,axis=1)/2
 assert signed>0 and np.isfinite(x).all() and np.min(area)>1e-11,(p.name,signed,min(area))
 assert abs(signed-step[p.stem]['mm3'])<step[p.stem]['mm3']*.002,(p,signed)
 bed=area[x[:,:,2].max(1)<1e-4].sum()
 assert bed>20
 cad[p.stem]=dict(bed_mm2=round(bed,2),solid_mm3=round(signed,3),tris=m,watertight=True)
assert len(cad)==11
assert len(list((out/'parts').glob('*.step')))==10
for p in out.rglob('*.step'):
 with p.open('rb') as f:
  assert b'ISO-10303-21;' in f.read(100)
  f.seek(-180,2);assert b'END-ISO-10303-21' in f.read()
assert len(read('sweep')['poses'])==28 and all(len(r['overlaps'])==0 and r['bodies']==182 for r in read('sweep')['poses'].values())
assert len(read('drivers'))==53 and all(not j['blocked'] for j in read('drivers'))
assert not any(read('access-plugs').values()) and not read('roll')['overlaps']
assert read('integration')['new_leafs']==180 and not read('integration')['contacts']
assert len((root/'reports/travel.csv').read_text(encoding='utf-8-sig').splitlines())==6602
assert not read('viewer')['errors'] and len(read('viewer')['cases'])==18
for row in read('copper'):assert row['violations']==[]
arch={}
for tag,n in [('A',291),('B',22)]:
 a=read('native-eda')[tag]
 assert a['native_strict_pcb'] and not a['schematic_messages'] and a['pins']==n
 cr=read('native-netlists')[tag.lower()]
 assert not cr['mismatches'] and not cr['properties'] and cr['planned_pins']==n
 prefix=out/'pcb'/tag/('GV5-'+tag+'-R1c')
 assert sha(prefix.with_suffix('.eprj2'))==a['pcb_archive_sha256']
 assert sha(Path(str(prefix)+'-TopPaste.GTP'))==a['paste_sha256']
 with sqlite3.connect(prefix.with_suffix('.eprj2').as_uri()+'?mode=ro&immutable=1',uri=True) as db:
  assert db.execute('pragma quick_check').fetchone()[0]=='ok'
  assert db.execute('select name from projects limit 1').fetchone()[0].strip('/')==prefix.name
 z=zipfile.ZipFile(prefix.with_suffix('.epro2'));assert z.testzip() is None
 s=z.read(next(k for k in z.namelist() if k.endswith('.epru'))).decode('utf-8-sig')
 assert s.count('"type":"PAD_NET"')==n
 assert s.count('"key":"NO_CONNECT"')==n-(259 if tag=='A' else 21)
 lines=s.split('"docType":"PCB"')[-1].split('"docType":"')[0]
 rows=[tuple(json.loads(u) for u in t.strip().removesuffix('|').split('||',1)) for t in lines.splitlines() if t.startswith('{"type"') and '||' in t and not '"DOCHEAD"' in t]
 exp=list(csv.DictReader((prefix.parent/'pins.csv').open(encoding='utf-8-sig')))
 refs={b['parentId']:b['value'] for h,b in rows if h['type']=='ATTR' and b['key']=='Designator'}
 nets={refs[j[1]]+'.'+j[2]:b.get('padNet','') or 'NC' for h,b in rows if h['type']=='PAD_NET' for j in [json.loads(h['id'])]}
 expected={v['焊盘']:v['网络'] for v in exp if v['类型']!='npth'}
 assert nets==expected,[(key,v,expected.get(key))for key,v in nets.items() if v!=expected.get(key)][:3]
 arch[tag]={'pcb_archive':True,'epro2_pin_count':len(nets),'SHA256':sha(prefix.with_suffix('.epro2'))}
for name,h in read('build-GV5-F103-monitor')['sha256'].items():
 f=out/'firmware'/name
 if f.exists():assert sha(f)==h
 else:
  for src in (root/'firmware').rglob(name):assert sha(src)==h
assert sha(out/'firmware/GV5-REF-F405-review.bin')==read('ref-build')['sha256']
assert read('firmware-tests')['usb_accessed']==False and 'PASS' in (root/'reports/ref-handler-test.txt').read_text()
assert not read('build-GV5-F103-monitor')['servo_drive_enabled']
source_matches={}
for p,h in read('ref-inputs').items():
 q=root.parent/'K230_Dummy_USB/firmware/dummy-ref-core-fw'/p
 source_matches[p]=sha(q)==h
assert all(source_matches.values()),source_matches
assert not list(out.rglob('*.zip'))
result=dict(scope='offline checks; no hardware',verified_links=len(links),pages=pdf,mesh=cad,native=arch,
 original_ref_inputs=source_matches,files={p.relative_to(root).as_posix():sha(p) for p in sorted(out.rglob('*')) if p.is_file()})
(root/'reports/delivery.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf8')
print('PASS',len(links),'relative links',pdf,len(cad),'watertight meshes,',len(result['files']),'output files;',arch)
