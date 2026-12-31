"""Pack local owner-supplied visual models as static mm coordinates for the web review."""
from kin import *
from source import V2,manifest
import trimesh as tr, json, base64,gzip,io,struct
from check_geometry import read_stl,read
D=json.loads((WORK/'dock.json').read_text(encoding='utf8'))
pose=np.array(D['pose'])
def normalize(v):
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1e-12)
def web():
    objects=[];size=0;total=0
    last=WORK/'webbase.json'
    old={w['name']:w for w in json.loads(last.read_text('utf8'))} if last.exists() else {}
    def obj(n,c,t,sector='arm',link=-1,split=(0,0,0),need=None):
        nonlocal size,total
        t=np.array(t,dtype=float)
        t=t[np.linalg.norm(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0]),axis=1)>1e-8]
        v,ii=np.unique(np.rint(t.reshape(-1,3)*1e4).astype(np.int32),axis=0,return_inverse=True)
        v=v/1e4
        f=ii.reshape(-1,3)
        if need and len(f)>need:
            m=tr.Trimesh(v,f,process=False)
            m=m.simplify_quadric_decimation(face_count=need)
            v,f=m.vertices,m.faces
        t=v[f]
        cross=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
        norm=normalize(cross)
        avg=np.zeros_like(v)
        # Angle weighted smooth normals only on continuous regions; retain sharp corners.
        for z in range(3):
            a=normalize(t[:,(z+1)%3]-t[:,z]);b=normalize(t[:,(z+2)%3]-t[:,z])
            angles=np.arccos(np.clip((a*b).sum(1),-1.,1.))
            np.add.at(avg,f[:,z],norm*angles[:,None])
        avg=normalize(avg)
        g=avg[f];g=np.where(((g*norm[:,None,:]).sum(2)>.915)[:,:,None],g,norm[:,None,:])
        xyz=np.rint(t*100).reshape(-1,3)
        assert abs(xyz).max()<32767, (n,abs(xyz).max())
        xyz=xyz.astype('<i2')
        normals=np.rint(np.clip(g,-1,1)*126).reshape(-1,3).astype('i1')
        raw=xyz.tobytes()+normals.tobytes()
        objects.append(dict(name=n,c=c,n=len(xyz),sector=sector,link=link,explode=split,
                        buf=base64.b64encode(raw).decode()))
        total+=len(t);size+=len(raw)
    # Original mechanical shoulder, covers and joint housings from the specific STEP; hardware detail included.
    transform=relative(pose)
    for i,p in enumerate(parts()):
        name=p['name']
        n=p['link']
        if i==21:color='#434e59'
        elif i==0:color='#bb3c31'
        elif i in [33,32,119]:color='#272f38'
        elif i in [89,118,142]:color='#525f6c'
        elif i in [26,27,81,100,159,130]:color='#b93c31'
        elif i in [168,169,150,151,170]:color='#34404b'
        elif i in (13,18,74,106,147,156):color='#4b5961'
        elif ('Dummy-00' in name):color='#283039'
        else:color='#87939f'
        hi=(26,27,29,81,95,100,159,73,74,86,87,90,91,156,148,33,32,119,17,88,13,18,142,130,105,15,143,144,145,146,147,150)
        if str(i) in old and i not in hi:
            objects.append(old[str(i)])
            continue
        s=read(i);t=apply(transform[n],s['v'])[s['t']]
        target=28000 if i in [21,0,89,118,142,168] else 6500 if i in [32,33,119,169] else 2900 if len(t)>22000 else 250
        if i in hi:target=max(target,51000 if i in (26,27,81,159,100) else 22000 if i in [13,18,74,73,147,105,17,15,146] else 9800)
        obj(str(i),color,t,'arm',n,need=target)
    for n in [5,6]:
        for visual in u.find('link[@name="link%d"]'%n).findall('visual'):
            gm=visual.find('geometry/mesh')
            if gm is None:
                cyl=visual.find('geometry/cylinder')
                if cyl is None:continue
                tri=tr.creation.cylinder(radius=float(cyl.get('radius'))*1000,height=float(cyl.get('length'))*1000,sections=32).triangles
                vname='flange'
            else:
                path=desc/gm.get('filename').split('dummy_description/')[1]
                if path.parent.name not in ('camera','gripper'):continue
                tri=read_stl(path);vname=path.stem
            rgb=np.fromstring(visual.find('material/color').get('rgba'),sep=' ')[:3]
            clr='#%02x%02x%02x'%tuple(np.rint(255*np.maximum(.18,rgb)).astype('i'))
            obj(vname,clr,apply(mats(pose)[n]@tf(visual.find('origin')),tri),'tool',n,need=2400)
    (WORK/'webbase.json').write_text(json.dumps(objects,separators=(',',':')),encoding='utf8')
    print('web rest model',len(objects),total,size,flush=True)
    return objects
def combine(data=None):
    if data is None:data=json.loads((WORK/'webbase.json').read_text(encoding='utf8'))
    for p in D['parts']:
        d=np.load(WORK/'dock'/(p['name']+'.npz'));t=d['v'][d['t']]
        n=normalize(np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])).repeat(3,axis=0)
        xyz=np.rint(t.reshape(-1,3)*100).astype('<i2')
        buf=xyz.tobytes()+np.rint(n*126).astype('i1').tobytes()
        data.append(dict(name=p['name'],c=p['color'],n=len(xyz),sector=p['zone'],link=p['attach'],explode=p['split'],buf=base64.b64encode(buf).decode()))
    raw=json.dumps(data,separators=(',',':')).encode()
    packed=base64.b64encode(gzip.compress(raw,6)).decode()
    print('web packed',len(packed),'meshes',len(data),'triangles',sum(a['n'] for a in data)//3,flush=True)
    (WORK/'pack.b64').write_text(packed,encoding='ascii')
if __name__=='__main__':combine(web())
