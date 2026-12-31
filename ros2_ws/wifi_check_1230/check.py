"""Camera audit. Original guarded feed and preview-only camera APIs. No images stored."""
import sys, time, base64, json, io, statistics, argparse
from pathlib import Path
from PIL import Image
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'native_ref'))
import live_feed as lf
lf.ensure_project_paths()
from dummy_driver.ref_native import usb_device
from tools.imitation.config import detect_hardware_ports
from tools.imitation.cameras import DualCameraHub

def main():
 ap=argparse.ArgumentParser()
 ap.add_argument('out',type=Path)
 ap.add_argument('--skip',type=int,choices=[1,2],required=True)
 ap.add_argument('--seconds',type=int,choices=range(5,61),required=True)
 ap.add_argument('--observe-stationary-enabled',action='store_true')
 ap.add_argument('--q',type=int,choices=[25,30,35,40,45])
 ap.add_argument('--udp',action='store_true')
 ap.add_argument('--pace',type=int,default=0,choices=(0,2,3,4,5))
 a=ap.parse_args()
 if a.pace:
    from workbench import wrist_stream
    old=wrist_stream._UDP_WORK
    anchor='                    off = end'
    assert old.count(anchor)==1
    wrist_stream._UDP_WORK=old.replace(anchor,anchor+'\n                    if off < total and off % '+str(1400*a.pace)+' == 0:\n                        time.sleep_ms(1)')
    compile(wrist_stream._server_script(udp=True,quality=25),'test','exec')
 if a.q and not a.udp:ap.error('--q requires --udp')
 if a.out.exists(): raise FileExistsError
 records=[]; counters={}
 class Stream:
    def write(self,line):
        m=json.loads(line)
        if m['name']!='joints':
            jpeg=base64.b64decode(m.pop('jpeg_b64'),validate=True)
            m['size']=len(jpeg)
            if m['seq']%12==0 or a.udp:
                im=Image.open(io.BytesIO(jpeg))
                assert im.size==(640,480)
                im.draft('L',(80,60))
                im.load()
                m['luma']=round(statistics.mean(im.convert("L").tobytes()),2)
        m['delivered_ns']=time.perf_counter_ns()
        records.append(m)
    def flush(self):pass
 class Hub(DualCameraHub):
    def stop(self,**kw):
        for name,client in [('cam_top',self.top_client),('cam_wrist',self.wrist_client)]:
            if client is None:continue
            d={k:getattr(client,k,None) for k in ('coalesced','expired','reconnects','invalid_packets','udp_incomplete','udp_missing','udp_reordered','udp_rcvbuf','udp_datagrams','udp_bytes','udp_partial_bytes','udp_one_short')}
            if client.clock: d.update(error_ms=client.clock.error_ms,clock_correction=getattr(client.clock,'correction_ms',None))
            counters[name]=d
        super().stop(**kw)
 def hub():
    return Hub(skip=1,wrist_skip=a.skip,log=lambda _:None,**({'wrist_udp':True,'wrist_quality':a.q or 25} if a.udp else {}))
 deps=lf.HardwareDeps(detect_hardware_ports,hub,usb_device)
 stats=lf.run_live_feed(seconds=a.seconds,wrist_skip=a.skip,wrist_quality=a.q,wrist_transport='udp' if a.udp else 'tcp',observe_stationary_enabled=a.observe_stationary_enabled,
                        deps=deps,stdout=Stream())
 result=dict(pace=a.pace,seconds=a.seconds,skip=a.skip,q=(a.q or 25) if a.udp else None,udp=a.udp,counters=counters,error=stats.error,records=records)
 a.out.write_text(json.dumps(result,separators=(',',':')),encoding='utf8')
 print("counters",counters,flush=True)
 for stream in ('cam_top','cam_wrist','joints'):
    seq=[x for x in records if x['name']==stream]
    if len(seq)<2:continue
    t=[m['received_ns'] for m in seq]
    g=[(b-u)/1e6 for u,b in zip(t,t[1:])]
    delay=sorted((r['received_ns']-r['sent_ns'])/1e6 for r in seq if r.get('sent_ns') is not None)
    print(stream,len(seq),'Hz',round((len(t)-1)*1e9/(t[-1]-t[0]),2),'gaps >200ms',sum(x>200 for x in g),'max',round(max(g),2),'latency P50 P95', [round(x,2) for x in (statistics.median(delay),delay[int(.95*len(delay))])] if delay else None,flush=True)
 if stats.error:raise SystemExit(1)
if __name__=='__main__':main()
