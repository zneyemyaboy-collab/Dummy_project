"""20 degree involute reference contours, millimetres. No tool fillet allowance.
Always generate tangencies and verify across every motion phase after changing stock.
A is a sector pair. B is a full pinion and two opposite rack flanks.
"""
from math import cos,sin,tan,radians,sqrt,acos,pi
A_MOD=.8
A_N=36
A_R=A_MOD*A_N/2
A_L=45.
A_C=4.6
A_Z=20.0
A_OX=11.2
A_OZ=4.5
B_MOD=.6
B_N=20
B_R=B_MOD*B_N/2
B_LEN=11*pi*B_MOD
B_BACK=10.5
PA=radians(20)
SHAVE=.054
def involute(t):return tan(t)-t
def spin(r,a):return r*cos(a),r*sin(a)
def teeth(m,n,indices,phase=0,sector=False,Ns=6):
 r=m*n*.5
 rb=r*cos(PA)
 rt=r+m
 rr=r-1.28*m
 q=2*pi/n
 def half(t):return q/4-SHAVE/(r*2)+involute(PA)-involute(acos(max(-1,min(1,rb/t))))
 rs=max(rr,rb)
 points=[]
 for i in indices:
  a=i*q+phase
  tail=half(rs)
  if not points:points.append(spin(rr,a-q/2))
  if rr<rs-1e-6:points.append(spin(rr,a-tail))
  # sample uniform in generating roll angle
  tn=sqrt((rs/rb)**2-1)
  tx=sqrt((rt/rb)**2-1)
  radii=[rb*sqrt(1+(tn+(tx-tn)*j/Ns)**2) for j in range(Ns+1)]
  points.extend(spin(t,a-half(t)) for t in radii)
  points.append(spin(rt,a))
  points.extend(spin(t,a+half(t)) for t in radii[::-1])
  if rr<rs-1e-6:points.append(spin(rr,a+tail))
  points.append(spin(rr,a+q/2))
 if sector:points.extend([spin(7.96,phase+(indices[-1]+.5)*q),spin(7.96,phase+(indices[0]-.5)*q)])
 else:points.pop()
 return points
def A_sector(right):
 # Right faces left. 5 degree stagger, not simply mirrored tooth peaks.
 p=teeth(A_MOD,A_N,list(range(-4,6)),pi+(0 if right else pi/A_N),True)
 return p if right else [(-x,z) for x,z in p[::-1]]
def B_pinion():
 return teeth(B_MOD,B_N,range(B_N))
def B_rack():
 pitch=B_MOD*pi
 q=pitch/4-SHAVE/2
 wtip=q-B_MOD*tan(PA)
 wroot=q+1.28*B_MOD*tan(PA)
 root=B_R+1.28*B_MOD
 face=B_R-B_MOD
 p=[(-B_LEN,B_BACK),(-B_LEN,root)]
 for i in range(-11,11):
  x=(i+.5)*pitch
  p.extend([(x-wroot,root),(x-wtip,face),(x+wtip,face),(x+wroot,root)])
 p.extend([(B_LEN,root),(B_LEN,B_BACK)])
 return p
