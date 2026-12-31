"""Extract paired workbench events; compare rigid-body static hypotheses only."""
from kin import *
from source import *
import itertools,json,csv,datetime as dt,math
Q=np.array(json.loads((WORK/'dock.json').read_text(encoding='utf8'))['pose'])
def t(v):return dt.datetime.fromisoformat(v['t']).timestamp()
def records():
    r=[json.loads(s) for s in (PROJECT/'K230_Dummy_USB/build/zero_watch/20261227_075228.jsonl').read_text(encoding='utf8').splitlines()]
    a=[]
    for i,v in enumerate(r):
        if v['kind']!='event' or 'emergency-stop' not in v['value'][:44]:continue
        b=[y for y in r[:i] if y['kind']=='joints' and t(y)<t(v)]
        c=[y for y in r if y['kind']=='joints' and .32<=t(y)-t(v)<=1.65]
        assert c and b and b[-1]['value'][1]==-75.0
        a.append(dict(ack=v['t'][11:],pretime=b[-1]['t'][11:],posttime=c[-1]['t'][11:],pre=b[-1]['value'],post=c[-1]['value']))
    print('9 pairs',a)
    with (OUT/'E01-Stop-events.csv').open('w',encoding='utf-8-sig',newline='') as file:
        w=csv.writer(file)
        w.writerow(['工作台回执本地时间（2026-12-27）','之前最后显示时间','之后窗口最后显示时间']+['前 J%d (°)'%i for i in range(1,7)]+['后 J%d (°)'%i for i in range(1,7)]+['J2 差值 (°)','J3 差值 (°)','取值说明'])
        for x in a:
            w.writerow([x['ack'],x['pretime'],x['posttime'],*x['pre'],*x['post'],round(x['post'][1]-x['pre'][1],3),round(x['post'][2]-x['pre'][2],3),'取回执前后工作台显示，后值取 0.32 至 1.65 秒内末次更新。非逐轴原始编码器。'])
    return a
def statics(q):
    mm=mats(q)
    rows=[u.find(f"link[@name='link{i}']/inertial") for i in range(2,7)]
    com=np.array([(mm[i+2]@tf(o.find('origin')))[:3,3] for i,o in enumerate(rows)])
    mass=np.array([float(o.find('mass').get('value')) for o in rows])
    v=np.array([0,0,-9.80665])*mass.reshape(-1,1)
    r={}
    for j in [2,3]:
        moment=np.cross(com[j-2:]-mm[j,:3,3],v[j-2:]).sum(axis=0)@mm[j,:3,2]/1000.
        lever=.1435 if j==2 else .1115
        r['J'+str(j)]=dict(tau_Nm=round(moment,4),force_N=round(abs(moment)/lever,2))
    return r
def gravity(q):
    # Gravity expressed in each link. Fixed mounting rotation drops out of an angular comparison.
    return mats(q)[[2,4,5],2,:3]
def diff(a,b):return np.rad2deg(np.arccos(np.clip(np.sum(a*b,axis=1),-1.,1.)))
def tilt():
    base=gravity(Q)
    angles=[]
    for turns in itertools.product((-1,0,1),repeat=4):
        k=np.array(turns)
        if not np.any(k):continue
        q=Q.copy();q[1:5]+=k*7.2
        deviations=diff(gravity(q),base)
        angles.append([*turns,*np.round(deviations,5),round(max(deviations),5)])
    yaw=Q.copy();yaw[0]+=7.2
    d=diff(gravity(yaw),base)
    assert max(d)<.0001
    # Yaw channel lateral shift of the centre of the two-colour fiducial under ±7.2 deg.
    H=mats(Q)[3,:3,3]
    optical=H+R.from_euler('y',16,degrees=True).apply([19,-20,-23.6])
    offsets=[R.from_euler('z',e,degrees=True).apply(optical)[1]-optical[1] for e in [-7.2,7.2]]
    direct=[next(a for a in angles if a[:4]==[int(i==j) for j in range(4)]) for i in range(4)]
    with (OUT/'E02-Tilt-test.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['J2 整圈数','J3 整圈数','J4 整圈数','J5 整圈数','T1 方向差 (°)','T2 方向差 (°)','T3 方向差 (°)','最大可观测方向差 (°)'])
        w.writerows(angles)
    print('minimum',min(a[-1] for a in angles),'individual channels',direct,'yaw',offsets)
    return dict(n=len(angles),worst=min(a[-1] for a in angles),singles=direct,yaw_mm=offsets)
def main():
    a=records()
    b=tilt()
    err=np.array([x['post'][1]+75 for x in a]);med=np.median(err)
    q=rest.copy();q[1]+=med
    dz=(mats(q)[3,2,3]-mats(rest)[3,2,3])
    print('gravity estimate',statics(Q))
    print('decline',err.min(),med,err.max(),dz)
    data=dict(pairs=a,J2_med=float(med),z_shift_mm=float(dz),sensors=b,statics=statics(Q))
    (WORK/'evidence.json').write_text(json.dumps(data,indent=1,ensure_ascii=False),encoding='utf8')
if __name__=='__main__':main()
