"""Delivery preflight. Local project files only."""
from pathlib import Path
import hashlib,csv,sys,struct,json,re,fitz
from collections import Counter
from PIL import Image
R=Path(__file__).resolve().parents[1]; O=R/'output'; M='文件核对表.csv'
sys.path.insert(0,str(R/'ref'))
import tracecheck
def read(n):return json.loads((R/'reports'/(n+'.json')).read_text('utf8'))
def digest(f):
 h=hashlib.sha256()
 with f.open('rb')as k:
  for b in iter(lambda:k.read(1024*1024),b''):h.update(b)
 return h.hexdigest()
def inspect(path):
 if path.suffix.lower()=='.stl':
  b=path.read_bytes();n=struct.unpack_from('<I',b,80)[0]
  assert len(b)==84+50*n
  e=Counter()
  for i in range(n):
   row=struct.unpack_from('<9f',b,96+i*50)
   a,c,d=row[:3],row[3:6],row[6:]
   for x,y in ((a,c),(c,d),(d,a)):e[x,y]+=1
  assert all(x!=y and n==1 and e[y,x]==1 for (x,y),n in e.items()),path
 if path.suffix.lower()=='.step':
  with path.open('rb')as f:
   assert b'ISO-10303-21'in f.read(54)
   f.seek(-120,2);assert b'END-ISO-10303-21'in f.read()
 if path.suffix=='.png':
  with Image.open(path)as a:a.verify()
 if path.suffix=='.pdf':
  with fitz.open(path)as d:
   assert len(d)==11
   for pg in d:
    assert pg.get_images() or len(pg.get_text())>100
 if path.suffix=='.csv':
  rows=list(csv.reader(path.open(encoding='utf-8-sig')))
  assert all(len(x)==len(rows[0])for x in rows)
 if path.suffix=='.html':
  s=path.read_text('utf8')
  assert '36.5' in s and '147.25' in s and 'RS485' not in s and 'S62-' not in s
  for n in re.findall(r'href="([.]/[^"]+)"',s):
   assert (O/n).exists(),n
def main():
 allfiles=[f for f in sorted(O.rglob('*')) if f.is_file() and f.name!=M]
 print('validate',len(allfiles),flush=True)
 for path in allfiles:
  assert path.stat().st_size and path.suffix.lower()!='.zip'
  inspect(path)
 for p in (R/'README.md',R/'ref/接入说明.md'):
  for f in re.findall(r'\]\(([^)]*)\)',p.read_text('utf8')):
   if f.startswith('http'):continue
   assert (p.parent/f).exists(),(p,f)
 for key in ['arm-upper','arm_B']:
  a=read(key);assert a['original']==180 and a['addon']==157
 u=read('arm-upper');assert abs(u['tip_z']-114.15)<.005 and not u['interference']
 assert not any(x['intersections']for x in read('arm-clearance').values())
 v=json.loads((R/'work/cadB/list.json').read_text('utf8'))
 assert [k for k in v if k.endswith('PCB')]==['REF-28D-CAN-PCB']
 assert len(v)==99
 assert not any(t in f.name for t in ('S62','RS485','F103')for f in allfiles)
 assert all(not a['overlap'] for a in read('fine-motion').values())
 assert all(a['passed'] for a in read('assemblyB'))
 assert all(read('kit')[n]['passed']for n in ('hand','kit','unit'))
 assert all(i['step_readback']and not i['mesh']['bad_directed_edges'] for i in read('partsB').values())
 assert read('tooth-sweep')['checked']==3301
 f=read('fov')['B'];assert f['pose_count']==67 and f['rays']==670 and not any(a[0]!=0 for series in f['blocked_or_out'].values()for a in series)
 v=read('viewer');assert v['webgl']['visible']=='337'and v['webgl']['compare']>0 and v['webgl']['stroke']>0 and not v['errors']
 for n in ('webgl','frames'):assert v[n]['drag']>0 and v[n]['mobile'] and v[n]['down']>0
 m=read('ref-observe')
 assert m['sha256']==digest(O/'firmware/BCAN-REF-observe.bin') and m['arm_writes_blocked']and m['gripper_writes_blocked']
 t=read('tests');assert t['PC_crc_flip_checks']==240 and t['version_sample']['hw']==6
 file=O/'接口/CAN-只读联调表.csv';assert tracecheck.scan(file,True)['matching_rows']==15 and not tracecheck.scan(file)['matching_rows']
 a=[(p.relative_to(O).as_posix(),p.stat().st_size,digest(p))for p in allfiles]
 with (O/M).open('w',encoding='utf-8-sig',newline='')as f:
  k=csv.writer(f);k.writerow(['相对路径','字节','SHA256']);k.writerows(a)
 r={'files_without_manifest':len(a),'bytes':sum(p[1]for p in a),'counts':dict(Counter(p.suffix for p in allfiles)),'in_service':False,'single_new_drive_board':True,'posture_variants':2}
 (R/'reports/delivery.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8')
 print('PASS',r)
if __name__=='__main__':main()
