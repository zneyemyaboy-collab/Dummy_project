"""Classical CAN loading and differential lumped-line screen.
This model is not an IBIS/EMC model. The project uses no live interface.
"""
import os
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
from scipy.linalg import expm
from pathlib import Path
import json,math
from experiments import savecsv,RESULTS
def bit_cost(nbytes):
    # 11-bit ID. From SOF through CRC sequence: 34 + 8n bits before stuffing.
    # Add CRC delimiter, ACK+delimiter, EOF, IFS (13 bits).
    return 47+8*nbytes+(33+8*nbytes)//4
def load():
    assert bit_cost(8)==135
    # 0x07 command + 0x23 ACK for six joints at 200 Hz. All 8-byte data frames.
    pairs=[(2,8),(2,6),(2,3),(2,3),(2,4),(2,3)]
    bw=6*2*bit_cost(8)*200
    samples=sum(bit_cost(x)+bit_cost(y)for x,y in pairs)/len(pairs)*200
    burst=12*bit_cost(8)
    return {'REF_sample_fraction':(1+3)/(1+3+2),'rate':42e6/7/(1+3+2),'max_8byte_frame_bits':bit_cost(8),
      'axes_kbps_upper':bw/1000,'status_kbps_upper':samples/1000,
      'total_status_pct_upper':100*(bw+samples)/1e6,
      'total_all8_pct_upper':100*(bw+400*bit_cost(8))/1e6,
      'burst_and_one_max_pair_us':burst+2*bit_cost(8),'requested_reply_deadline_ms':22,
      'assumptions':'200 Hz per axis, one reply per axis, 200 gripper transactions/sec total. No errors or traffic besides these nodes.'}
def diffusion(term,tail=.15,Z=120,extra=35,reverse=False,sub=2,step=.5,capture=False):
    # Pi-equivalent ladder with a Thevenin dominant driver and high-Z recessive output.
    spans=[.5]+[.30]*5+[tail]
    lengths=np.repeat(spans,sub)/sub
    n=len(lengths)+1
    dest=0 if reverse else n-1;src=n-1 if reverse else 0
    # Pair L,C from assumed Zdiff and tprop = 5 ns/m. Lumped parasitic input+ESD capacitances are varied.
    L=Z*5e-9*lengths;C=5e-9/Z*lengths
    cp=np.zeros(n);cp[1:]+=C/2;cp[:-1]+=C/2
    cp[::sub]+=12.e-12;cp[-1]+=extra*1e-12
    rp=.28*lengths
    g=np.zeros(n);g[::sub]=1/50000
    for k in term:g[k*sub]+=1/120.
    # State order is [bus differential voltages, series currents, internal driver level, 1].
    N=2*n+1
    def mat(on):
        A=np.zeros((N,N))
        for j in range(n):
            A[j,j]=-g[j]/cp[j]
        for j in range(n-1):
            A[j,n+j]=-1/cp[j];A[j+1,n+j]=1/cp[j+1]
            A[n+j,j]=1/L[j];A[n+j,j+1]=-1/L[j];A[n+j,n+j]=-rp[j]/L[j]
        if on:
            A[src,src]-=1/(cp[src]*39.);A[src,-2]=1/(cp[src]*39.)
            A[-2,-1]=3.3/15.e-9
        A[-2,-2]=-1/15.e-9
        return expm(A*(step*1.e-9))
    vec=np.zeros(N);vec[-1]=1
    T=np.arange(0,2000+step/2,step);data=[0.]
    for on in (True,False):
        A=mat(on)
        for i in range(round(1000/step)):
            vec=A@vec;data.append(vec[dest])
    a=np.array(data)
    h=float(np.interp(2000/3,T,a));l=float(np.interp(1000+2000/3,T,a))
    def sustained(up):
        z=a[T<=1000] if up else a[T>=1000]
        bad=np.where(z<.9 if up else z>.5)[0]
        return 0 if not len(bad)else min(1001.,(bad[-1]+1)*step)
    # A DC solve is independent of the dynamic time integration.
    G=np.diag(g);b=np.zeros(n);G[src,src]+=1/39.;b[src]=3.3/39
    for k,r in enumerate(rp):
        G[k,k]+=1/r;G[k+1,k+1]+=1/r;G[k,k+1]-=1/r;G[k+1,k]-=1/r
    exact=np.linalg.solve(G,b)[dest]
    if term: assert abs(exact-a[int(1000/step)])<.004
    mark='none'if not term else '_'.join(map(str,term))
    if capture:np.savetxt(RESULTS/'traces'/('line_'+mark+'.csv'),np.c_[T,a],delimiter=',',header='ns,differential_V',comments='',fmt='%.9g')
    return dict(ending_nodes=mark,equiv_ohm=120/len(term)if term else'open',tail_m=tail,ohm=Z,extra_pF=extra,
      drive='28D_to_REF'if reverse else'REF_to_28D',segments_per_span=sub,dt_ns=step,
      settled_high_ns=sustained(True),settled_low_ns=sustained(False),Vdom_sample=h,Vrec_sample=l,
      Vpeak=max(a),Vtrough=min(a),steady_dom_error_mV=(exact-a[int(1000/step)])*1000,
      screen_dom_margin_V=h-.9,screen_rec_margin_V=.5-l,terminators_valid=term==(0,7))
def main():
    rows=[]
    for t in ((0,7),(0,6),(0,6,7),(0,),(7,),()):
        for rev in [False,True]:
            rows.append(diffusion(t,reverse=rev,capture=not rev))
    for tail in [.10,.3,.5]:
        for Z in (85,100,120):
            for C in (10,75,150):
                for direction in (False,True):
                    rows.append(diffusion((0,7),tail,Z,C,direction))
    fine=diffusion((0,7),sub=4,step=.25)
    a=rows[0]
    assert abs(fine['Vdom_sample']-a['Vdom_sample'])<.003 and abs(fine['Vrec_sample']-a['Vrec_sample'])<.003
    rows.append(fine)
    savecsv('can_line.csv',rows)
    valid=[r for r in rows if r['terminators_valid']]
    data={'load':load(),'nominal':a,'fine':fine,'case_count':len(rows),
       'valid_cases':len(valid),'lowest_dom_sample_V':min(x['Vdom_sample']for x in valid),
       'highest_rec_sample_V':max(x['Vrec_sample']for x in valid),
       'slowest_settling_ns':max(max(x['settled_high_ns'],x['settled_low_ns'])for x in valid),
       'limits':'Differential cable model only. No transceiver propagation delay, tolerance, ground shift, EMI, retransmission, mailbox or scheduler guarantee.'}
    (RESULTS/'network.json').write_text(json.dumps(data,indent=2),'utf8')
    print('CAN',len(rows),data['load']);print('proper end worst case',data['slowest_settling_ns'],data['lowest_dom_sample_V'],data['highest_rec_sample_V'])
if __name__=='__main__':main()
