"""Read-only evidence extraction for the Ren V2 hardware folder; no USB access."""
import hashlib,csv,json
from pathlib import Path
import olefile,struct,re
out=Path(__file__).resolve().parent
root=next(out.parents[1].glob('1.Dummy*/*/1.Hardware'))
def getf(n,e):
 return next(p for p in (root/n).rglob('*') if p.name.lower().endswith(e.lower()))
def dat(f,s):
 with olefile.OleFileIO(f) as o:return o.openstream(s).read()
def kv(b):
 return {k.upper():v for k,v in (s.split('=',1) for s in b.rstrip(b'\x00').decode("gbk",'replace').split('|') if '=' in s)}
def records(b):
 i=0
 while i<len(b):
  n=struct.unpack_from('<I',b,i)[0]&0xffffff;i+=4
  yield b[i:i+n];i+=n
def objs(f,s):return [kv(b) for b in records(dat(f,s+'/Data'))]
def pads(f):
 b=dat(f,'Pads6/Data');o=0
 while o<len(b):
  assert b[o]==2,(o,b[o]);o+=1;r=[]
  for _ in range(6):
   n=struct.unpack_from('<I',b,o)[0];o+=4
   r.append(b[o:o+n]);o+=n
  k=r[4];name=r[0][1:].decode('ascii','replace')
  net,_,comp=struct.unpack_from('<HHH',k,3)
  x,y=struct.unpack_from('<ii',k,13)
  yield name,comp,net,x,y
def pc(n):
 f=getf(n,'.PcbDoc')
 nets=[x['NAME'] for x in objs(f,'Nets6')];cs=objs(f,'Components6');rows=list(pads(f))
 return {c['SOURCEDESIGNATOR']:(c['SOURCELIBREFERENCE'],c['PATTERN'],{p[0]:nets[p[2]] if p[2]!=65535 else 'NC' for p in rows if p[1]==i}) for i,c in enumerate(cs)}
def sch(n):
 for f in sorted((root/n).rglob('*.SchDoc')):
  rec=[kv(q) for q in records(dat(f,'FileHeader'))][1:]
  for i,c in enumerate(rec):
   if c.get('RECORD')!='1':continue
   props={a.get('NAME'):a.get('TEXT','') for a in rec if a.get('OWNERINDEX')==str(i) and a.get('RECORD') in ('34','41')}
   yield f.name,props.get('Designator',''),props.get('Comment'),c.get('LIBREFERENCE'),props
def audit():
 rows=[];src=[];processed={}
 for n in ('ref-controller','motor35','motor42'):
  f=getf(n,'.PcbDoc')
  contacts=pc(n);processed[n]=contacts
  sc={q[1]:q for q in sch(n)}
  focus=['P1','P2','P3','U8','D2','R27','R29','U3','L1','D5'] if n=='ref-controller' else ['P1','P2','P3','U6','L1','U7','D1','D2','R20','D4','R13','R14']
  for ref in focus:
   job=sc[ref];lib,pat,pins=contacts[ref];v=job[4].get('Value','') if job[2]=='=value' else job[2]
   for k in sorted(pins,key=lambda v:int(v) if v.isdigit() else 1000):
    rows.append([n,job[0],ref,v,pat,k,pins[k]])
  if n=='ref-controller':
   nets=[d['NAME'] for d in objs(f,'Nets6')]
   for name,c,k,x,y in pads(f):
    if c==65535 and k<len(nets) and nets[k] in ('VCC_IN','GND'):
     rows.append([n,'PCB','free-pad','PCB origin mm',f'({x*.00000254:.2f} / {y*.00000254:.2f})',name,nets[k]])
  for file in [f]+list(f.parent.glob('*.SchDoc')):
   src.append([str(file.relative_to(root)),hashlib.sha256(file.read_bytes()).hexdigest()])
 for n in ['motor35','motor42']:
  c=processed[n];p=c['P1'][2]
  assert p==c['P2'][2] and [p[str(j+1)] for j in range(6)]==['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']
  assert c['P3'][2]['2']=='SWCLK' and c['P3'][2]['3']=='SWDIO'
  assert set(c['R20'][2].values())=={'GND','PGND'} and set(c['D1'][2].values())=={'VCC','VCC_IN'}
  assert c['U6'][0]=='ME3116' and c['L1'][2]['2']=='VCC_5V'
 c=processed['ref-controller']
 assert c['P3'][2]['1']==c['R27'][2]['1']==c['R29'][2]['1']=='NetP3_1'
 assert c['R27'][2]['2']=='3V3' and c['R29'][2]['2']=='VCC_5V'
 with (out/'RenV2-pads.csv').open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(['工程','图纸','位号','标注','封装或位置','焊盘号','PCB网络']);w.writerows(rows)
 (out/'RenV2-files.json').write_text(json.dumps(src,ensure_ascii=False,indent=2),encoding='utf-8')
 print('Read',len(src),'Altium documents;',len(rows),'selected pads. Checks passed.')
if __name__=='__main__':audit()
