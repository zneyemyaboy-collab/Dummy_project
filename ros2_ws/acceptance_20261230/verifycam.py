"""Acceptance only: subscribe to replay, never connect to a camera or robot."""
import json, sys, os, time, signal, subprocess, base64
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
assert os.environ['ROS_LOCALHOST_ONLY']=='1' and os.environ['ROS_DOMAIN_ID']=='72'
src=Path(sys.argv[1])
rows=[json.loads(line) for line in src.read_text().splitlines()]
assert all(rows[i]['received_ns']<=rows[i+1]['received_ns'] for i in range(len(rows)-1))
rclpy.init(args=[])
node=Node('independent_pair_check')
frames={'cam_top':[],'cam_wrist':[]}
messages=[]
def receive(name,msg):
    frames[name].append((msg.header.frame_id,msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
        msg.format,bytes(msg.data)==original[name]))
original={r['name']:base64.b64decode(r['jpeg_b64']) for r in rows}
for name in frames:
    node.create_subscription(CompressedImage,'/dummy_replay/'+name+'/image_raw/compressed',
        lambda msg,n=name:receive(n,msg),qos_profile_sensor_data)
node.create_subscription(String,'/dummy_replay/camera_pairs',lambda msg:messages.append(json.loads(msg.data)),qos_profile_sensor_data)
proc=subprocess.Popen(['ros2','run','dummy_driver','camera_replay','--ros-args','-p','file:='+str(src),'-p','speed:=1.0','-p','max_skew_ms:=30.0'],start_new_session=True)
deadline=time.monotonic()+35
try:
    while proc.poll() is None and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
    for _ in range(20):rclpy.spin_once(node,timeout_sec=.02)
    print('return',proc.poll(),'camera frames',{k:len(v) for k,v in frames.items()}, 'pairs',len(messages))
    print('first pair',messages[:1])
    Path('independent.json').write_text(json.dumps(dict(frames=frames,pairs=messages)))
    assert proc.poll()==0
    for stream in frames.values():
        assert len(stream)>25 and all(s[3] and 'jpeg' in s[2].lower() for s in stream)
        assert all(b[1]>a[1] for a,b in zip(stream,stream[1:]))
    assert len(messages)>25
    assert node.count_publishers('/joint_states')==0
    print('SUBSCRIBER_OK')
finally:
    if proc.poll() is None:
        os.killpg(proc.pid,signal.SIGINT)
        proc.wait(timeout=15)
    node.destroy_node()
    rclpy.shutdown()
