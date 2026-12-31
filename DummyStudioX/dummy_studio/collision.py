"""使用 URDF 碰撞体的凸包进行离散筛查。未找到分离平面时保守报告重叠。"""
from __future__ import annotations
from itertools import combinations, product
import math
import numpy as np
from .motion import MODEL, ASSETS, frames

with np.load(ASSETS/"hulls.npz",allow_pickle=False) as f:
    PARTS=[(item["link"],item["key"],f[item["key"]]) for item in MODEL["collisions"]]
SKIP = {frozenset(pair) for pair in MODEL["skip"]}
PAIRS=[(i,j) for i,j in combinations(range(len(PARTS)),2) if PARTS[i][0]!=PARTS[j][0]
       and frozenset((PARTS[i][0],PARTS[j][0])) not in SKIP]
CORNERS=np.array(list(product((-.5,.5), repeat=3)))
LABELS={"base":"底座", **{f"link{i}":f"连杆 {i}" for i in range(1,7)}}
LABELS["link6"]="夹爪"
EXTRA_DIRS=np.array([(1,y,z) for y,z in product((-1,0,1),repeat=2) if y or z]+[(0,1,-1),(0,1,1)],float).T

def _overlap(first,second):
    """轴对齐包围盒、斜投影和支持映射分离检测。"""
    a,al,ah=first
    b,bl,bh=second
    if (ah<bl).any() or (bh<al).any():
        return False
    ap,bp=a@EXTRA_DIRS,b@EXTRA_DIRS
    if (ap.max(0)<bp.min(0)).any() or (bp.max(0)<ap.min(0)).any():
        return False
    # 寻找 Minkowski 差集的分离超平面。只在所有顶点分列两侧时返回不相交。
    v=(ah+al-bh-bl)*.5
    for _ in range(32):
        vv=float(v@v)
        if vv<1.e-9:
            break
        s=a[(a@v).argmin()]-b[(b@v).argmax()]
        if s@v>1.e-7:
            return False
        edge=v-s
        d=float(edge@edge)
        if d<1.e-10:
            break
        v=v-edge*min(1.,(vv-s@v)/d)
    return True

def bounds(verts):
    return (verts,verts.min(0),verts.max(0))

class Scene:
    def __init__(self,boxes):
        self.obstacles=[(b["name"],bounds(CORNERS*b["size"]+b["center"])) for b in boxes]
    def check(self,q,gap=25.,chain=None):
        chain=frames(q) if chain is None else chain
        shapes=[]
        dh=(gap-25.)*.5
        dz=math.sqrt(45.**2-dh**2)-45.
        for link,key,verts in PARTS:
            if key in ("link6_2","link6_3") and gap!=25.:
                verts=verts+np.array([0.,dh*(-1 if key=="link6_2" else 1),dz])
            f=chain[link]
            shape=bounds(verts@f[:3,:3].T+f[:3,3])
            if link!="base" and shape[1][2]<-1.e-5:
                return [LABELS[link],"桌面"]
            for name,obstacle in self.obstacles:
                if _overlap(shape,obstacle):
                    return [LABELS[link],name]
            shapes.append(shape)
        for i,j in PAIRS:
            if _overlap(shapes[i],shapes[j]):
                return [LABELS[PARTS[i][0]],LABELS[PARTS[j][0]]]
        return None

    def audit(self,rows,cancel=None):
        """每个分段均补采样，单轴步长最多 1°、夹爪步长最多 1 mm。"""
        last=rows[0]
        count=0
        for row in rows:
            if cancel is not None and cancel.is_set():
                raise InterruptedError("已被新输入替代")
            steps=max(1,math.ceil(max(abs(x-y) for x,y in zip(row[1:],last[1:]))))
            for k in range(1,steps+1):
                point=row if k==steps else [x+(y-x)*k/steps for x,y in zip(last,row)]
                count+=1
                if count>32000:
                    raise ValueError("轨迹过长，请分段规划")
                collision=self.check(point[1:7],point[7])
                if collision:
                    raise ValueError(f"{point[0]:.2f} 秒附近，{collision[0]}与{collision[1]}的碰撞包络重叠，请调整点位或障碍物")
            last=row
        return count
