"""Dimension-faithful orthographic and calibrated camera previews of the STEP meshes."""
import json,sys,math,gzip,base64,ctypes,subprocess,os
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
ROOT=Path(__file__).resolve().parents[1]
WORK=ROOT/'work'
OUT=ROOT/'output'
PICT=OUT/'views'
sys.path.insert(0,str(ROOT/'cad'))
from teeth import *
DLL=WORK/'metal.dll'
if not DLL.exists() or DLL.stat().st_mtime<(ROOT/'tools/metal.cpp').stat().st_mtime:
 subprocess.run(['g++','-std=c++17','-O3','-shared','-static','-o',str(DLL),str(ROOT/'tools/metal.cpp')],check=True)
lib=ctypes.CDLL(str(DLL))
i=ctypes.c_int;p=ctypes.c_void_p
lib.draw.argtypes=[i,i,p,p,p,i,i,p,p,p,i,i]
lib.light.argtypes=[i,i,p,p,p,p,p,ctypes.c_float,p,i]
lib.rays.argtypes=[i,p,p,p,p,i,p,i]
for f in [lib.draw,lib.light,lib.rays]:f.restype=None
def ptr(m):return m.ctypes.data
def matx(d):
 t=math.radians(d);c,s=math.cos(t),math.sin(t)
 return np.array([[1.,0,0],[0,c,-s],[0,s,c]],np.float32)
def maty(d):
 t=math.radians(d);c,s=math.cos(t),math.sin(t)
 return np.array([[c,0,s],[0,1.,0],[-s,0,c]],np.float32)
def matz(d):
 t=math.radians(d);c,s=math.cos(t),math.sin(t)
 return np.array([[c,-s,0],[s,c,0],[0,0,1.]],np.float32)
def vec(a):return np.array(a,dtype=np.float32)
def normalize(v):return vec(v/np.linalg.norm(v))
def orbit(eye,up):
 z=normalize(eye);x=normalize(np.cross(up,z));y=np.cross(z,x)
 return np.array([x,y,z],dtype=np.float32)
ANGLE={'A':47.,'B':44.}
def look(d):
 s=matx(-d)
 pivot=vec([0.,-80.,13.])+matx(-47.)@vec([0.,35.,14.8])
 return pivot-s@vec([0.,35.,14.8]),s
def az(g):return math.degrees(math.asin((g/2.+A_C-A_R)/A_L))
def tips(k,g):
 if k=='A':
  b=A_Z+A_L*math.cos(math.radians(az(g)))
  return b+9.5,b+37.5,b+23.5,b+38.
 return 85.25,107.90,96.65,108.15
def operate(k,t,g,ang):
 n=t['n'];a=t['g'];M=np.eye(3,dtype=np.float32);o=vec([0,0,0]);b=o.copy()
 sign=-1 if a.endswith('-L') else 1
 if k=='old':b[2]=-20.6
 if k in ['A','B']:
  if a.startswith('jaw'):
   b[0]=(g-33)*.5*sign
   if k=='A':b[2]=tips(k,g)[0]-tips(k,33)[0]
  if a.startswith(('rod','gear')):
   outer=a.startswith('rod');o=vec([sign*(A_R+A_OX*outer),0,A_Z+A_OZ*outer])
   M=maty((az(g)-az(33))*sign)
  if a=='pinion':
   M=matz(-math.degrees((g-33)/12));o=vec([0,0,0])
 if k in ['KA','KB'] and (n.startswith(('K0'+'1','K-REF','K-Board','K-Nut','K-Post'))):
  o=vec([0,-45.30602261,-2.50380383]);M=matx(ANGLE[k[1]]-ang)
 return M,b+o-M@o
def color(n,c,m):
 r=vec(c)/255
 f={'bright':1.12,'metal':.99,'grip':.10,'poly':.43}.get(m,.7)
 if 'Mini8' in n or 'Rail-' in n:r=vec([.675,.71,.744]);f=1.18
 if 'HW-' in n:r*=.83
 if 'K-REF-PCB' in n:f=.40
 if m=='grip':r=vec([.072,.08,.091])
 if 'Pad' in n:r=vec([.073,.085,.09])
 return r,f
@lru_cache(6)
def get(k):
 if k=='old':m=json.loads(gzip.decompress(base64.b64decode((ROOT.parent/'gripper_v5_design/work/model.b64').read_bytes())))
 else:m=json.load(gzip.open(WORK/('B-long/meshB.json.gz' if k=='long' else 'mesh'+k+'.json.gz'),'rt'))
 out={}
 for t in m:
  if k=='old':
   pos=np.frombuffer(base64.b64decode(t['b']),'<i2').reshape((-1,3)).astype('f')/100.
   idx=np.arange(len(pos),dtype=np.int32).reshape((-1,3))
  else:
   pos=np.frombuffer(base64.b64decode(t['v']),'<i2').reshape((-1,3)).astype('f')/t['den']
   idx=np.frombuffer(base64.b64decode(t['i']),'<u4' if t['wide'] else '<u2').reshape((-1,3)).astype(np.int32)
  n=t['n']
  if not len(pos):continue
  out[n]=(pos,idx,*color(n,t['c'],t.get('m','metal')),t['g'])
 return out
def scene(k,g=33.,cam=False,ang=None,arm=False,include=None,explode=0.,old=False):
 if ang is None:ang=ANGLE.get(k,47.)
 d={}
 keys=[k]+(['K'+k] if cam else [])+((['arm','mountA' if k=='A' else 'mount'] if (WORK/'meshmount.json.gz').exists() and (WORK/'meshmountA.json.gz').exists() else ['arm']) if arm else [])
 skip={'HW-Tie-F1','HW-Tie-F-1'} if k=='A' else {f'HW-Wing{t}_{j}'for t in (-1,1) for j in (0,2)}
 for key in keys:
  for n,(pos,tris,c,f,a) in get(key).items():
   if (cam and n in skip) or (arm and ('mount' in keys or 'mountA' in keys) and n in ['Arm-131','Arm-132','Arm-133','Arm-134']):continue
   if include and not include(n):continue
   T,b=operate(key,{'n':n,'g':a},g,ang)
   if explode>0:
    b+=explode*displace(k,n,pos)
   d[n]=(pos@T.T+b,tris,c,f)
 return d
def displace(k,n,pts):
 x,y,z=(pts.min(axis=0)+pts.max(axis=0))*.5
 if n.startswith(('00-','HW-J6')):return vec([0,0,-29])
 if 'Mini8' in n:return vec([0,0,-15])
 if n.startswith('K'):return vec([0,-37,-12])
 if k=='A':
  if n.startswith(('A01','HW-Flange')):return vec([0,0,0])
  if n.startswith(('A04','A05','HW-Tie-F')):return vec([0,-51,16])
  if n.startswith(('A02','A03','HW-Motor')):return vec([0,19*np.sign(y),16])
  if n.startswith(('A08','A09','A10','A11','A12','HW-Horn','HW-Fixed','JR-Fixed')):return vec([7*np.sign(x),33*np.sign(y),16])
  if n.startswith(('A13','A14','IN','HW-Blade','JR-Blade')):return vec([12*np.sign(x),0,49])
  return vec([0,0,16])
 if n.startswith('B02'):return vec([12,-6,15])
 if n.startswith(('REF-28D','HW-Tie-M25')):return vec([-16,4,19])
 if n.startswith(('REF-2830',)):return vec([0,0,56])
 if n.startswith(('B04','HW-Face')):return vec([0,0,68])
 if n.startswith(('B06','HW-Stem')):return vec([0,0,88])
 if n.startswith(('B05','HW-Grub')):return vec([0,-5,89])
 if n.startswith(('B07','HW-Stop')):return vec([0,0,120])
 if n.startswith(('REF-Rail','HW-Rail')):return vec([0,0,131])
 if n.startswith('B08'):return vec([31*np.sign(x),-11,98])
 if n.startswith(('REF-MGN',)):return vec([5*np.sign(x),0,142])
 if n.startswith(('B09','HW-Saddle')):return vec([5*np.sign(x),0,161])
 if n.startswith(('B10','B11','HW-Blade','IN')):return vec([5*np.sign(x),0,180])
 return vec([0,0,0])
def render(d,size=(1200,1350),scale=7.,cent=(0,0,34),eye=(.75,-1.6,.80),up=(0,0,1),aa=1,ao=22,lens=None,return_aux=False):
 W,H=size[0]*aa,size[1]*aa
 M=orbit(eye,up);P=vec(cent)
 if lens is not None:
  P,R=look(lens)
  s=json.loads((ROOT/'reports/k230-intrinsics.json').read_text())
  U=s['camera_matrix'];K=s['dist_coeffs']
  M=vec([R[:,0],-R[:,1],-R[:,2]])
  scale=U[0][0]/109
 xyz=vec([W/2,H/2,0])
 zbuf=np.full((H,W),-9999,dtype='f')
 norm=np.zeros((H,W,3),dtype='f');groups=np.zeros((H,W),np.int32)
 albedo=[vec([0,0,0])];shine=[0.];key=['-']
 for n,(pts,ids,c,f) in d.items():
  a=np.ascontiguousarray((pts-P)@M.T,dtype='f')
  if lens is None:v=a*vec([scale*aa,-scale*aa,1.])+xyz
  else:
   u=a[:,0]/np.maximum(-a[:,2],.01)
   b=-a[:,1]/np.maximum(-a[:,2],.01)
   j=1. # Apply distortion after the ideal perspective render, not in distant geometry.
   v=np.column_stack(((U[0][0]*u*j+U[0][2]+.5)*W/400,(U[1][1]*b*j+U[1][2]+.5)*H/240,a[:,2]))
   v=np.clip(v,-100000,100000)
  v=np.ascontiguousarray(v,dtype='f')
  if not len(v):continue
  lib.draw(W,H,ptr(zbuf),ptr(norm),ptr(groups),len(pts),len(ids),ptr(v),ptr(a),ptr(ids),len(key),int(lens is not None))
  albedo.append(c);shine.append(f);key.append(n)
 pixels=np.zeros((H,W,4),np.uint8);albedo=vec(albedo);shine=vec(shine)
 lib.light(W,H,ptr(zbuf),ptr(norm),ptr(groups),ptr(albedo),ptr(shine),scale*aa*W/(size[0]*aa),ptr(pixels),ao)
 if lens is not None:
  import cv2
  cv2.setNumThreads(1)
  # For every destination pixel find the pinhole ray using the measured radial model.
  M2=np.array([[U[0][0]*W/400,0,(U[0][2]+.5)*W/400-.5],[0,U[1][1]*H/240,(U[1][2]+.5)*H/240-.5],[0,0,1.]])
  grid=np.stack(np.meshgrid(np.arange(W,dtype=np.float32),np.arange(H,dtype=np.float32)),axis=-1)
  rays=cv2.undistortPoints(grid.reshape((-1,1,2)),M2,np.array(K),P=M2).reshape((H,W,2))
  pixels=cv2.remap(pixels,rays,None,cv2.INTER_LINEAR)
  if return_aux:
   groups=cv2.remap(groups,rays,None,cv2.INTER_NEAREST);zbuf=cv2.remap(zbuf,rays,None,cv2.INTER_NEAREST)
 im=Image.fromarray(pixels)
 if aa!=1:im=im.resize(size,Image.Resampling.LANCZOS)
 return (im,key,groups,zbuf) if return_aux else im
def bg(im,c='#f1f3f5'):
 a=Image.new('RGB',im.size,c);a.paste(im,(0,0),im.getchannel('A'));return a
def plain(k,g=33.,**kw):
 return bg(render(scene(k,g),**kw))
if __name__=='__main__':
 for k in 'AB':
  im=plain(k,33.,size=(720,847),scale=4.65,aa=2)
  im.save(WORK/('studio'+k+'.png'))
  bg(render(scene(k,66.),size=(800,480),aa=2,lens=ANGLE[k])).save(WORK/('testcam'+k+'.png'))
  print('ok',k,flush=True)
