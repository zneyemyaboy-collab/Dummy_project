from kin import *
O=mats(rest)[3][:3,3]; M=R.from_euler('y',15,degrees=True).as_matrix()
def read(i):return np.load(WORK/('c%03d.npz'%i))
def local(i):
    x=read(i); return ((x['v']-O)@M)[x['t']]
def grid(t,P,idx=2):
    T=t[:,:,np.roll(np.arange(3),2-idx)]
    block=P.min(0); cap=P.max(0)
    T=T[((T[:,:,:2].max(1)>=block).all(1))&((T[:,:,:2].min(1)<=cap).all(1))]
    aa,bb,cc=T[:,0],T[:,1],T[:,2]
    b,c=bb-aa,cc-aa
    det=b[:,0]*c[:,1]-b[:,1]*c[:,0]
    sel=abs(det)>1e-10
    a,b,c,det=[x[sel] for x in [aa,b,c,det]]
    for p in P:
        h=p-a[:,:2]
        s=(h[:,0]*c[:,1]-h[:,1]*c[:,0])/det
        r=(h[:,1]*b[:,0]-h[:,0]*b[:,1])/det
        vs=(s>=-1e-6)&(r>=-1e-6)&(s+r<=1+1e-6)
        yield np.unique((a[vs,2]+b[vs,2]*s[vs]+c[vs,2]*r[vs]).round(3))
if __name__=='__main__':
    xx=np.arange(76,125,.5)
    t=local(21)
    print('x',xx[::2])
    for y in [16,17,18,19,20,21,22,23,24]:
        val=[]
        for v in grid(t,np.array([[x,y] for x in xx])):
            vv=v[v<23.49]
            val.append('-' if len(vv)==0 else 'X' if 23.5-vv.max()<6 else 'o' if 23.5-vv.max()<7.5 else '.')
        print(y,''.join(val))
    for x in range(90,116):
        P=np.array([[x,y] for y in [18.5,20,21.5]])
        print(x,[(23.5-v[v<23.49].max()).round(1) for v in grid(t,P)])
    for i in [21,118,142,89]:
        t=local(i)
        print(i,'u,w extents',t.min((0,1)).round(3),t.max((0,1)).round(3))
        if i==118:
            print('under',list(grid(t,np.array([[111,y] for y in [-2,-1,0,3,8,13,15]]))))
