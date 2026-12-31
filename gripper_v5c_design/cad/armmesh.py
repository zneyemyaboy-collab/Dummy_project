from survey import *
import gc,base64,gzip
from model import ROOT
def armcolor(i):
 n=stem()[str(i).zfill(3)][0]
 if i in [26,27,81,100,159,171]:return (.684,.086,.099)
 if i in [13,18,74,106,147,156]:return (.156,.173,.194)
 if i in [15,17,73,105,146,158]:return (.109,.12,.135)
 if i in [0,21,32,33,89,101,118,119,130,142,150,168,169]:return (.203,.225,.257) if i not in (32,33,119,169) else (.153,.176,.208)
 if '螺' in n:return iron if '铜' not in n else copper
 return steel
@lru_cache(None)
def stem():return json.loads((cache/'leaves.json').read_text('utf8'))
def main():
 m=[];size=0
 for id,(n,b) in stem().items():
  i=int(id);s=read(i);c=armcolor(i)
  pts,tri=s.tessellate(.105,.45)
  a=np.array([v.toTuple() for v in pts])
  den=50; assert np.abs(a).max()*den<32766
  v=np.rint(a*den).astype('<i2')
  idx=np.array(tri,dtype='<u2' if len(a)<65536 else '<u4')
  q={'n':'Arm-'+id,'g':'base','c':[round(v*255) for v in c],'m':'bright' if i in (26,27,81,100,159) else 'metal','den':den,'v':base64.b64encode(v.tobytes()).decode(),'i':base64.b64encode(idx.tobytes()).decode(),'wide':bool(len(a)>=65536)}
  size+=len(tri);m.append(q)
  del pts,tri,a,v,idx,s
  if i%24==0:print('arm',id,size,flush=True);gc.collect()
 (ROOT/'work'/'mesharm.json.gz').write_bytes(gzip.compress(json.dumps(m,separators=(',',':')).encode(),compresslevel=4,mtime=0))
 print('complete',len(m),size,flush=True)
if __name__=='__main__':main()
