"""Read board coordinates from the official CanMV-K230 LP4 V3.0 EasyEDA project."""
from pathlib import Path
import io,zipfile,hashlib,json
root=Path(__file__).resolve().parents[1];out=root/'work'/'supplier';file=out/'k230.epro'
url='https://download.kendryte.com/developer/k230/HDK/CanMV-K230%E5%B7%A5%E7%A8%8B%E8%AE%BE%E8%AE%A1%E6%96%87%E4%BB%B6/ProDocument_CanMV-K230-LP4-V3.0-20240509.epro'
if not file.exists():
 import requests
 r=requests.get(url,timeout=40,headers={'Referer':'https://www.kendryte.com/','User-Agent':'Mozilla/5.0'})
 r.raise_for_status();file.write_bytes(r.content)
sha=hashlib.sha256(file.read_bytes()).hexdigest()
assert sha=='14d25ec39c6fa5e6cb9624edbdaffb0b659b82daddfd18a91ecab601d5258555'
z=zipfile.ZipFile(file)
d=json.loads(z.read('project.json'))
u=[json.loads(v) for v in z.read(next(n for n in z.namelist() if n.endswith('.epcb'))).decode('utf8').splitlines() if v.startswith('[')]
def by(k):return [t for t in u if t[0]==k]
profile=[v[6] for v in by('POLY') if v[4]==11]
x0=min(t[0] for t in profile);y0=max(t[1] for t in profile)
def mm(v):return round(v*.0254,3)
def xy(x,y):return mm(x-x0),mm(y0-y)
w,h=xy(max(t[0] for t in profile),min(t[1] for t in profile))
holes=[[v[1],*xy(v[6],v[7]),mm(v[9][1])] for v in by('PAD') if v[9][0]=='ROUND']
items={}
for t in by('COMPONENT'):
 a={i[7]:i[8] for i in by('ATTR') if i[3]==t[1]}
 n=a.get('Designator','')
 if n not in ('U2','U20','U15','HDMI1','JP1','J2','J3','U22','U23','SW1','SW2','SW3','FPC1','FPC2','J1'):continue
 fp=a['Footprint']
 items[n]=[*xy(t[4],t[5]),t[3],t[6],d['footprints'][fp]['title']]
 if n=='U2':
  foo=[json.loads(v) for v in z.read(f'FOOTPRINT/{fp}.efoo').decode('utf8').splitlines() if v.startswith('[')]
  assert any(i[0]=='POLY' and i[6][:3]==['CIRCLE',0,0] for i in foo)
assert w==85 and h==56 and len(holes)==8
r={'url':url,'sha256':sha,'board_mm':[w,h],'origin':'PCB bounding box top left, component view. X right, Y down. PCB coordinates in mm. Footprint location does not establish the optical entrance pupil.','holes':holes,'components':items,'lens_xy':items['U2'][:2],'assumed_lens_height':6.00,'assumed_pcb_thickness':1.6}
(root/'reports/k230.json').write_text(json.dumps(r,ensure_ascii=False,indent=2),encoding='utf8')
a=json.loads((root.parent/'K230_Dummy_USB/calibration_data/results/camera_intrinsics.json').read_text(encoding='utf8'))
q={k:a[k] for k in ('image','camera_matrix','dist_coeffs','rms_px','model')}
(root/'reports/k230-intrinsics.json').write_text(json.dumps(q,indent=2),encoding='utf8')
print(w,h,items['U2'],holes)
