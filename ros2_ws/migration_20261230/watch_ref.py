"""Windows REF 只读转发，目标固定为本机 ROS 2 虚拟机，不启动或更改虚拟机。"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

BASE = Path(__file__).resolve().parents[2]
SSH = ["ssh","-o","BatchMode=yes","-o","ServerAliveInterval=4","-o","ServerAliveCountMax=2","-o","ConnectTimeout=6",
       "-o","StrictHostKeyChecking=yes","-o","IdentitiesOnly=yes","-p","6022",
       "-i",str(Path.home()/".ssh"/"dummy_vm"),"liyq@127.0.0.1"]
ENV = ("cd ~/dummy_ros2_1230 && source /opt/ros/humble/setup.bash && "
       "source install/setup.bash && export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 && ")


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--read-usb',action='store_true',help='显式开启只读 REF 采集')
    ap.add_argument('--verify',action='store_true',help='同时在来宾独立订阅 100 帧')
    ap.add_argument('--count',type=int,default=300)
    a=ap.parse_args()
    if not a.read_usb:
        ap.print_help()
        return
    if not 2<=a.count<=1200 or (a.verify and a.count<140):
        ap.error('采样范围 2～1200，带验证至少 140')
    probe = publisher = None
    sys.path.insert(0,str(BASE/"Dummy_Direct"))
    import ref_observe as ref
    try:
        subprocess.run(SSH+[ENV+"test -f graph_check.py && python3 -c 'import dummy_driver.observation, rclpy'"],
                       check=True,timeout=25,stdin=subprocess.DEVNULL)
        if a.verify:
            probe=subprocess.Popen(SSH+[ENV+"exec python3 -u graph_check.py live"],stdin=subprocess.DEVNULL)
        with ref.open_ref() as reader:
            reader.verify()
            print("stream_power_rgb verified, observation only",flush=True)
            publisher=subprocess.Popen(SSH+[ENV+"exec python3 -u -m dummy_driver.observation"],
                                       stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,bufsize=1)
            prev=None
            blocked=0
            for seq in range(a.count+1):
                while True:
                    prompt=publisher.stdout.readline()
                    if not prompt:
                        raise RuntimeError("虚拟机未请求下一帧")
                    if prompt.strip()==f"SAMPLE {seq}":
                        break
                    print(prompt.rstrip())
                if seq==a.count:
                    break
                start=time.perf_counter()
                s=reader.snapshot()
                rtt=(time.perf_counter()-start)*1000
                if s.flags&3 or s.state or s.fault:
                    raise RuntimeError("检测到使能、流式活动或故障，只读测试停止")
                why=ref.reason(s,prev,rtt)
                blocked+=bool(why)
                prev=s.tick
                row=dict(tick_us=s.tick,request=seq,raw_deg=s.deg,oldest_ms=s.age,
                         rtt_ms=round(rtt,3),flags=s.flags,state=s.state,fault=s.fault,
                         enabled=False,blocked=why)
                publisher.stdin.write(json.dumps(row)+"\n")
                publisher.stdin.flush()
                time.sleep(.05)
            publisher.stdin.close()
            print(publisher.stdout.read())
        if publisher.wait(timeout=20):
            raise RuntimeError("ROS 观察节点异常")
        if probe and probe.wait(timeout=60):
            raise RuntimeError("ROS 订阅复核未通过")
        print("REF samples",a.count,"blocked for control",blocked)
    finally:
        for proc in (publisher,probe):
            if proc and proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=5)


if __name__=='__main__':
    main()
