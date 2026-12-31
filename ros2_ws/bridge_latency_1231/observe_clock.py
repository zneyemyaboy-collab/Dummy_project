"""Compare Windows perf_counter to VM monotonic time over the existing loopback SSH link. No robot interaction."""
import time,subprocess,sys,json
from pathlib import Path
base=Path(__file__).resolve().parent
tag=sys.argv[1]
assert tag.isalnum()
cmd=['ssh.exe','-T','-o','BatchMode=yes','-o','ConnectTimeout=32','-o','StrictHostKeyChecking=yes','-o','IdentitiesOnly=yes','-p','6022','-i',str(Path.home()/'.ssh/dummy_vm'),'liyq@127.0.0.1',
     "python3 -u -c 'import sys,time\nfor line in sys.stdin:\n print(time.monotonic_ns())'"]
p=subprocess.Popen(cmd,stdin=subprocess.PIPE,stdout=subprocess.PIPE,bufsize=0,creationflags=subprocess.CREATE_NO_WINDOW)
try:
    with (base/(tag+'_clock.jsonl')).open('x') as f:
        for cycle in range(75):
            if ((base/(tag+'_writes.json')).exists() or ((base/(tag+'_runtime.txt')).exists() and not tag.startswith('sim'))) and cycle>1:break
            samples=[]
            for _ in range(8 if cycle==0 else 4):
                start=time.perf_counter_ns()
                p.stdin.write(b't\n')
                stamp=int(p.stdout.readline())
                end=time.perf_counter_ns()
                samples.append((start,stamp,end))
            best=min(samples,key=lambda r:r[2]-r[0])
            print(json.dumps(samples),file=f,flush=True)
            if cycle%10==0:print(cycle,'best rtt ms',round((best[2]-best[0])/1e6,2),flush=True)
            time.sleep(2.5)
finally:
    p.stdin.close()
    try:p.wait(timeout=4)
    except subprocess.TimeoutExpired:p.terminate()
