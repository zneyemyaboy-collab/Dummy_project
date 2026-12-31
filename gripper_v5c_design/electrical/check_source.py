"""Read ONLY original Altium net/pad records, no user settings or device I/O."""
from pathlib import Path
import struct,re,olefile,hashlib,json
root=Path(__file__).resolve().parents[1]
src=next(root.parent.glob('1.Dummy*/*/1.Hardware/motor35/**/Motor-35.PcbDoc'))
def chunk(buf,i):
 n=struct.unpack_from('<I',buf,i)[0]
 assert 0<n<50000 and i+4+n<=len(buf),(i,n)
 return buf[i+4:i+4+n],i+4+n
def rows(o,name):
 buf=o.openstream(name+'/Data').read()
 i=0;l=[]
 while i<len(buf):
  s,i=chunk(buf,i); l.append(dict(z.split('=',1) for z in s.rstrip(b'\0').decode('latin-1').split('|') if '='in z))
 return l
def get():
 with olefile.OleFileIO(src) as o:
  c=rows(o,'Components6');n=rows(o,'Nets6')
  buf=o.openstream('Pads6/Data').read()
  expect=struct.unpack_from('<I',o.openstream('Pads6/Header').read())[0]
  pos=0;out=[];count=0
  while pos<len(buf):
   assert buf[pos]==2,(pos,buf[pos])
   pos+=1;s=[]
   for j in range(6):
    if buf[pos:pos+4]==b'\x00\x00\x00\x00':s.append(b'');pos+=4;continue
    v,pos=chunk(buf,pos);s.append(v)
   count+=1
   ni,_,ci=struct.unpack_from('<HHH',s[4],3)
   if ci==65535:continue
   ref=c[ci]['SOURCEDESIGNATOR'];pin=s[0][1:].decode('latin-1')
   if ref not in ['P1','P2']:continue
   out.append(dict(ref=ref,footprint=c[ci]['PATTERN'],pin=int(pin),net=n[ni]['NAME'] if ni!=65535 else 'NC'))
  assert count==expect
  return sorted(out,key=lambda u:(u['ref'],u['pin']))
if __name__=='__main__':
 x=get()
 print([(t['ref'],t['pin'],t['net']) for t in x])
 y={'source':str(src.relative_to(root.parent)),'sha256':hashlib.sha256(src.read_bytes()).hexdigest(),'source_pads':x}
 (root/'reports/Motor35-P2.json').write_text(json.dumps(y,ensure_ascii=False,indent=2),encoding='utf8')
