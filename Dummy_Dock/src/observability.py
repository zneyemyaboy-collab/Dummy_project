"""Kinematic identifiability at the D1 reference. Not controller code.
Ideal 50:1, rigid links, no drift. Includes every in-limit integer shift from Q only.
"""
from evidence import *
def vectors(q2,q3,q4,q5):
    r,t,z,k=np.deg2rad(q2),np.deg2rad(q2+q3),np.deg2rad(q4),np.deg2rad(q5)
    vec2=np.stack((-np.sin(r),-np.cos(r),np.zeros_like(r)),axis=-1)
    x,y,w=-np.sin(t)*np.cos(z),np.sin(t)*np.sin(z),np.cos(t)
    vec4=np.stack((x,y,w),axis=-1)
    vec5=np.stack((x*np.cos(k)-w*np.sin(k),-x*np.sin(k)-w*np.cos(k),y),axis=-1)
    return [vec2,vec4,vec5]
def check():
    lower=[-170,-75,35,-180,-120];upper=[170,90,180,180,120]
    ks=[np.arange(math.ceil((a-q)/7.2),math.floor((b-q)/7.2)+1,dtype=int) for a,b,q in zip(lower,upper,Q)]
    rnd=np.random.default_rng(712)
    eq=[]
    for _ in range(151):
        q=rnd.uniform(lower,upper)
        eq.append(np.abs(gravity([*q,0])-vectors(*q[1:])).max())
    print('formula vs URDF',max(eq))
    assert max(eq)<2e-8
    ref=vectors(*Q[1:5])
    y,z,t=np.meshgrid(*ks[2:],indexing='ij')
    y,z,t=y.flatten(),z.flatten(),t.flatten()
    num=0
    best=1e6;hit=None
    for x in ks[1]:
        a=vectors(Q[1]+x*7.2,Q[2]+y*7.2,Q[3]+z*7.2,Q[4]+t*7.2)
        gaps=np.rad2deg(np.arccos(np.clip(np.minimum(np.minimum(a[0]@ref[0],a[1]@ref[1]),a[2]@ref[2]),-1.,1.)))
        mask=(x==0)&(y==0)&(z==0)&(t==0)
        gaps[mask]=np.inf
        num+=int((~mask).sum())
        mid=int(np.argmin(gaps))
        if gaps[mid]<best-1e-9:best=gaps[mid];hit=[int(x),int(y[mid]),int(z[mid]),int(t[mid])]
    print(num,best,hit)
    # Take a fixed point on the checker near the elbow, compare the planimetric displacement.
    a=np.deg2rad(16)
    point=mats(Q)[3,:3,3]+np.array([19*np.cos(a)-23.6*np.sin(a),-20.,-19*np.sin(a)-23.6*np.cos(a)])
    h=ks[0][ks[0]!=0]
    dz=2*np.linalg.norm(point[:2])*abs(np.sin(np.deg2rad(h*3.6)))
    print('J1',len(h),float(dz.min()),'pt',point)
    assert num>800000 and best>6.94
    # In a local box around the nominal parked pose, test all 16 corner cases plus 256 random samples.
    perturb=np.vstack((np.array(list(itertools.product([-1.,1.],repeat=4))),rnd.uniform(-1,1,(256,4))))
    margin={}
    for extent in [.25,.5,1.0]:
        vals=perturb*extent+Q[1:5]
        u=[x for x in vectors(*vals.T)]
        gmax=np.max(np.rad2deg(np.arccos(np.clip(np.stack([u[k]@ref[k] for k in range(3)]),-1,1))))
        gmin=1e6
        for delta in itertools.product([-7.2,0.,7.2],repeat=4):
            if not any(delta):continue
            v=vectors(*(vals+np.array(delta)).T)
            d=np.rad2deg(np.arccos(np.clip(np.stack([v[k]@ref[k] for k in range(3)]),-1,1)))
            gmin=min(gmin,float(d.max(axis=0).min()))
        margin[str(extent)]={'max_reference_deg':float(gmax),'min_shift_deg':gmin}
    print('sensitivity',margin)
    out=dict(n=num,ks=[[int(k[0]),int(k[-1])] for k in ks],q=Q.tolist(),min_max_diff_deg=float(best),example=hit,min_yaw_offset_mm=float(dz.min()),n_yaw=len(h),crosscheck_max=float(max(eq)),per_axis_posture_perturbation=margin)
    (WORK/'observability.json').write_text(json.dumps(out,indent=1),encoding='utf8')
if __name__=='__main__':check()
