"""Oriented-box surface screen on exact original STEP tessellations. No planner or serial."""
from kin import *
import sys, json, time, struct
from cloud_analyse import read
def normalize(t):
    return t/np.maximum(1e-15,np.linalg.norm(t,axis=-1,keepdims=True))
def tri_box(t,center,rot,half,tol=0):
    # Box local axes in columns. Bounding check in world before SAT.
    h=half+tol
    a=np.abs(rot)@h
    c=np.all(t.max(1)>center-a,1)&np.all(t.min(1)<center+a,1)
    if not c.any():return False
    t=(t[c]-center)@rot
    t=t[np.all(t.max(1)>-h,1)&np.all(t.min(1)<h,1)]
    if len(t)==0:return False
    e=np.roll(t,-1,1)-t
    n=np.cross(e[:,0],e[:,1])
    ax=np.concatenate([n[:,None,:],np.cross(e[:,:,None,:],np.eye(3)[None,None,:,:]).reshape(len(t),9,3)],axis=1)
    proj=t@ax.transpose((0,2,1))
    ex=np.abs(ax)@h
    return bool(np.any(np.all((proj.min(1)<=ex+1e-10)&(proj.max(1)>=-ex-1e-10),1)))
def ry(a):return R.from_euler('y',a,degrees=True).as_matrix()
def get_boxes():
    detail=json.loads((WORK/'dock.json').read_text(encoding='utf8'))
    ang=detail['margin']
    entries=[]
    for p in detail['parts']:
        label=p['name']
        v=np.load(WORK/'dock'/(label+'.npz'))['v']
        if p['kind']=='fastener':continue
        if label in ['A01_Foot','A03_Pillar','A04_Spacer_8p5']:a=0
        elif label.startswith(('T2','T3','B02')):a=15.
        else:a=15.+ang
        r=ry(a)
        def add(name,c,h):entries.append(dict(name=name,link=p['attach'],c=np.array(c),h=np.array(h),r=r))
        z=v@r
        if label.startswith('B01'):
            # Two conservative outer rectangles plus the raised shoe.
            H=np.array(detail['center'])
            for suffix,lo,hi in [('root',[91.5,12.6,23.5],[118,24.4,30]),('arm',[105,-2,23.5],[118,15.6,30]),('land',[106,-1.85,30],[117,3.15,33.706536/math.cos(math.radians(ang))+117*math.tan(math.radians(ang))-1.5])]:
                lo,hi=np.array(lo),np.array(hi)
                add(label+'_'+suffix,H+r@((lo+hi)*.5),.5*(hi-lo))
        else:
            add(label,r@((z.min(0)+z.max(0))*.5),.5*(z.max(0)-z.min(0)))
    return entries
def read_stl(path):
    dt=np.dtype([('n','<3f'),('v','<9f'),('a','<u2')])
    return np.fromfile(path,dtype=dt,offset=84)['v'].reshape(-1,3,3).astype(float)*1e3
def arms():
    items=[]
    for a in parts():
        n=a['id']
        d=read(n)
        vv=d['v'];tt=d['t']
        items.append((str(n),a['link'],vv,tt))
    for linkno in [5,6]:
        for vis in u.find('link[@name="link%d"]'%linkno).findall('visual'):
            geom=vis.find('geometry/mesh')
            if geom is None:continue
            p=desc/geom.attrib['filename'].split('dummy_description/')[1]
            if p.parent.name not in ('camera','gripper'): continue
            t=apply(mats(rest)[linkno]@tf(vis.find('origin')),read_stl(p))
            items.append((p.stem,linkno,t.reshape(-1,3),np.arange(t.size//3).reshape(-1,3)))
    return items
class Tester:
    def __init__(self):
        self.detail=json.loads((WORK/'dock.json').read_text(encoding='utf8'))
        self.q0=np.array(self.detail['pose'])
        self.fromdock=np.linalg.inv(relative(self.q0))
        self.boxes=get_boxes()
        self.arm=arms()
        self.restangles=relative(rest)
        self.cache={}
        self.pm={}
        for name,i,vs,ts in self.arm:
            self.pm[name]=(np.mean([vs.min(0),vs.max(0)],axis=0),np.ptp(vs,axis=0)/2.)
    def scan(self,q,tol=-.02,fast=False):
        M=relative(q)
        dM=M@self.fromdock; rm=[x[:3,:3] for x in M]
        out=[];active=[]
        for b in self.boxes:
            t=b['link'];name=b['name']
            if t<0: c=b['c'];rn=b['r']
            else:
                c=apply(dM[t],b['c']);rn=dM[t,:3,:3]@b['r']
            active.append((t,name,c,rn,b['h']))
        centers=np.array([v[2] for v in active])
        radii=np.array([np.abs(v[3])@v[4] for v in active])
        for n,i,vs,ts in self.arm:
            p,h=self.pm[n]
            h=np.abs(rm[i])@h
            p=apply(M[i],p)
            tests=np.where(np.all(np.abs(centers-p) < (h+radii+max(.0,tol)),axis=1))[0]
            for k in tests:
                t,name,c,r,half=active[k]
                if fast and (i==t or (i==0 and t<0)):continue
                origin=(c-M[i,:3,3])@rm[i]
                local=rm[i].T@r
                key=(n,name,tuple(np.round(origin,7)),tuple(local.ravel().round(7)),tol)
                if key not in self.cache:
                    self.cache[key]=tri_box(vs[ts],origin,local,half,tol)
                if self.cache[key]:out.append([name,n])
        return out
def check():
    t=Tester()
    print('poses and mesh groups',len(t.arm),len(t.boxes))
    runs={}
    for title,q in [('dock',t.q0),('factory-rest',rest),('open',[0,-35,155,2.742609,5,0]),('test1',[0,-73,176,0,0,0]),('test2',[0,-70,170,0,0,0])]:
        s=t.scan(q)
        runs[title]=s
        print(title,s,flush=True)
    (WORK/'mesh_screen.json').write_text(json.dumps(runs,indent=1),encoding='utf8')
    # Discrete geometry studies in isolation, not a trajectory. No control interfaces.
    sets={}
    q0=t.q0.copy()
    for i,angles in [(0,[-7.2,-2,-1,-.5,0,.5,1,2,7.2]),(3,[-7.2,-3,-1,0,1,3,7.2]),(4,[-7.2,-1,1,7.2])]:
        for v in angles:
            q=q0.copy();q[i]=v
            hits=t.scan(q,fast=True)
            sets['J%d/%g'%(i+1,v)]=hits
    levels=[(0,0),(.05,-.05),(.2,-.2),(.5,-.5),(1,-1),(2,-2),(3,-3),(5,-5),(8,-8),(10,-10),(15,-15),(20,-20),(25,-20),(30,-22),(35,-23),(39,-24)]
    for i,(a,b) in enumerate(levels):
        q=q0.copy();q[1]+=a;q[2]+=b
        sets['section/%02d'%i]=t.scan(q,fast=True)
    (WORK/'clearance.json').write_text(json.dumps(dict(hits=sets,levels=levels),indent=1),encoding='utf8')
    print('nonzero',[(k,v) for k,v in sets.items() if v],flush=True)
if __name__=='__main__':check()
