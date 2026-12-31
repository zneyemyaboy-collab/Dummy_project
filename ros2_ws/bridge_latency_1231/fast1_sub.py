"""Independent local ROS subscriber. Verify image transport and timing without saving camera pixels."""
import json,sys,os,time,statistics
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from PIL import Image
from io import BytesIO

assert os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get("ROS_DOMAIN_ID")=='72'
out=Path(sys.argv[1])
rclpy.init(args=[])
n=Node('independent_live_audit')
qos=QoSProfile(depth=40,reliability=ReliabilityPolicy.BEST_EFFORT)
frames={'cam_top':[], 'cam_wrist':[]}
pairs=[]
issues=[]
pixels={}
def image(name,m):
    arrival=time.monotonic_ns()
    rows=frames[name]
    b=bytes(m.data)
    stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
    if (not b.startswith(b'\xff\xd8') or not b.rstrip(b'\0').endswith(b'\xff\xd9')
            or 'jpeg' not in m.format.lower() or not m.header.frame_id):
        issues.append("format_"+name)
    if rows and stamp<=rows[-1][0]:issues.append("time_"+name)
    if len(rows)%15==0:
        try:
            im=Image.open(BytesIO(b))
            im.load()
            assert im.width==640 and im.height==480
            im=im.convert('L').resize((24,18))
            pixels.setdefault(name,[]).append(round(statistics.mean(im.tobytes()),2))
        except Exception:issues.append('decode_'+name)
    rows.append((stamp,len(b),arrival))
for name in frames:
    n.create_subscription(CompressedImage,'/dummy_observe/'+name+'/image_raw/compressed',
                          lambda m,key=name:image(key,m),qos)
n.create_subscription(String,'/dummy_observe/camera_pairs',lambda m:pairs.append(dict(json.loads(m.data),sub_received_ns=time.monotonic_ns())),qos)
# Pay the one-time image plugin initialization before the live stream.
warm=BytesIO()
Image.new('RGB',(16,16)).save(warm,'JPEG')
warm.seek(0)
with Image.open(warm) as test_image:
    test_image.load()
warm.close()
executor=SingleThreadedExecutor()
executor.add_node(n)
print("subscriber ready",flush=True)
start=time.monotonic();prev=0;last=start
try:
    while time.monotonic()-start < float(sys.argv[2]):
        executor.spin_once(timeout_sec=.1)
        count=sum(len(f) for f in frames.values())
        if count>prev:prev=count;last=time.monotonic()
        if count and time.monotonic()-last>4:break
    stats=dict(counts={k:len(v) for k,v in frames.items()},pairs=len(pairs),errors=issues,
               decoded={k:len(v) for k,v in pixels.items()},luma=pixels,
               frame_rates={k:round(1e9*(len(v)-1)/(v[-1][0]-v[0][0]),2) for k,v in frames.items() if len(v)>1})
    print({k:v for k,v in stats.items() if k!='luma'},flush=True)
    if pairs:print('keys',list(pairs[0]),flush=True)
    out.write_text(json.dumps({'stats':stats,'images':frames,'pairs':pairs},ensure_ascii=False))
    assert not issues and min(map(len,frames.values()))>=10 and len(pairs)>0
finally:
    executor.remove_node(n)
    executor.shutdown()
    n.destroy_node()
    rclpy.shutdown()
