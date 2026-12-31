"""Local-only calibration workload, never opens USB. Uses isolated ROS domain 79."""
from pathlib import Path
import base64, json, time, sys, subprocess, io, struct, argparse, os, statistics
from PIL import Image
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent/'migration_20261230'))
from watch_ref import SSH,ENV
ap=argparse.ArgumentParser()
ap.add_argument('tag')
ap.add_argument('--seconds',type=int,default=22,choices=range(4,61))
ap.add_argument('--wire',choices=['json','binary'],default='json')
ap.add_argument('--teardown',type=float,default=2.5)
ap.add_argument('--phase',type=int,default=4,choices=range(-14,15))
a=ap.parse_args()
tag=a.tag
assert tag.isalnum() and not (root/(tag+'_runtime.txt')).exists()
def jpg(size,c):
    buf=io.BytesIO()
    Image.new("RGB",(640,480),c).save(buf,'JPEG')
    frame=buf.getvalue()
    n=size-len(frame)-4
    assert 0<n<65000
    return frame[:2]+b'\xff\xfe'+struct.pack('>H',n+2)+os.urandom(n)+frame[2:]
frames={'cam_top':jpg(25400,(82,93,77)), 'cam_wrist':jpg(19000,(100,96,88))}
arm={"name":"joints","q_deg":[0.,-75.,180.,0.,0.,0.],"age_ms":5,"rtt_ms":1.0,"enabled":False,"state":0,"fault":0}
cmd=ENV.replace('ROS_DOMAIN_ID=72','ROS_DOMAIN_ID=79').strip()+f" python3 -B -u perf1231/trace_receiver.py {tag} {a.wire}"
assert 'ROS_DOMAIN_ID=79' in cmd
with (root/(tag+'_runtime.txt')).open('x',encoding='utf8') as err:
    proc=subprocess.Popen([*SSH,cmd],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,creationflags=subprocess.CREATE_NO_WINDOW)
    try:
        assert proc.stdout.readline().strip()==b'READY'
        print('Ready',tag,flush=True)
        line_stats=[]
        ns=time.perf_counter_ns
        t0=ns()+200_000_000
        for i in range(a.seconds*30):
            deadline=t0+i*1_000_000_000//30
            if deadline>ns():time.sleep(max(0,(deadline-ns())/1e9))
            stamp=ns()
            # One leading joint sample, two concurrent cameras, then right bracket.
            dt=a.phase*1_000_000
            top=stamp-5_000_000-max(0,dt)
            wrist=top+dt
            entries=[dict(arm,seq=i+1,received_ns=stamp),dict(name='cam_top',seq=i+1,sent_ns=top,received_ns=top+4_000_000),dict(name='cam_wrist',seq=i+1,sent_ns=wrist,received_ns=wrist+1_500_000)]
            for obj in entries:
                data=frames.get(obj['name'],b'')
                if a.wire=='json':
                    if data:obj['jpeg_b64']=base64.b64encode(data).decode()
                    packet=json.dumps(obj,separators=(',',':')).encode()+b'\n'
                else:
                    from dummy_driver.live_wire import encode_block
                    packet=encode_block(obj,data)
                tx=ns()
                proc.stdin.write(packet)
                proc.stdin.flush()
                line_stats.append([obj['name'],obj['seq'],obj['received_ns'],tx,ns()])
        print('input finished',len(line_stats),'elapsed_s',round((ns()-t0)/1e9,3),flush=True)
        if a.wire=='binary':
            from dummy_driver.live_wire import END
            proc.stdin.write(END)
            proc.stdin.flush()
        time.sleep(a.teardown)
        proc.stdin.close()
        assert proc.wait(timeout=30)==0
        (root/(tag+'_writes.json')).write_text(json.dumps(line_stats))
    finally:
        if proc.poll() is None:proc.terminate()
