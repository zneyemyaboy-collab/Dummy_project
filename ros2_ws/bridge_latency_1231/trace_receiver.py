"""Benchmark wrapper in an isolated VM domain. Stores only monotonic times and IDs."""
import os,sys,json,time
from pathlib import Path
import rclpy
from dummy_driver.camera_live import CameraLiveNode
clock=time.monotonic_ns
class Tracer(CameraLiveNode):
    def __init__(self):
        self.traces=[]
        self.entered=0
        super().__init__()
    def _handle_line(self,*args,**kwargs):
        self.entered=clock()
        return super()._handle_line(*args,**kwargs)
    def _publish_frame(self,frame):
        t=clock()
        super()._publish_frame(frame)
        self.traces.append([frame.name,frame.seq,frame.received_ns,self.entered,t,clock()])
    def _publish_fused_pair(self,fused):
        t=clock()
        super()._publish_fused_pair(fused)
        self.traces.append(['pair',fused.pair.pair_index,fused.mid_ns,self.entered,t,clock()])
    def _sleep_interruptible(self,sec):
        result=super()._sleep_interruptible(sec)
        if not self.traces:print('READY',flush=True)
        return result

assert os.environ['ROS_DOMAIN_ID']=='79' and os.environ['ROS_LOCALHOST_ONLY']=='1'
tag=sys.argv[1];assert tag.isalnum()
args=['--ros-args','-p','startup_delay_sec:=1.5']
if sys.argv[2]=='binary':args+=['-p','wire_format:=binary','-p','early_skew_ms:=14.0']
rclpy.init(args=args)
node=Tracer()
try:node.run_stdin()
finally:
    node.destroy_node()
    rclpy.shutdown()
    Path('/media/sf_DummyShare/ros2_20261230/bridge_latency_1231',tag+'_traces.json').write_text(json.dumps(node.traces))
