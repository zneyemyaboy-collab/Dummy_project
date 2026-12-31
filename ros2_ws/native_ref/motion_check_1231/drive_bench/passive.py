"""显式读取已休眠且失能的主控。没有串口、SWD、CAN、唤醒、复位或电机写入路径。"""
from pathlib import Path
from datetime import datetime
import argparse
import json
import sys
import threading
from hashlib import sha256

HERE=Path(__file__).resolve().parent
RESULTS=HERE/'results'
sys.path.insert(0,str(HERE.parent/'pose'))
import pose_read as pr


def sample(count=300):
    rows=[]
    out=dict(type='stationary_ref_read_only',started=datetime.now().astimezone().isoformat(),
             requested=count,pose_read_sha256=sha256(Path(pr.__file__).read_bytes()).hexdigest(),
             completed=False,can_capture=False,drive_firmware_identified=False,load_test=False)
    file=RESULTS/('ref_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
    try:
        pr.collect(threading.Event(),count,rows.append)
        out['completed']=len(rows)==count
    except Exception as e:
        out['error']=f'{type(e).__name__}: {e}'
        raise
    finally:
        out['ended']=datetime.now().astimezone().isoformat()
        if len(rows)>1:out['summary']=pr.summarize(rows)
        out['rows']=rows
        with file.open('x',encoding='utf8') as f:json.dump(out,f,ensure_ascii=False,indent=1)
        print(file.name,'samples',len(rows),'complete',out['completed'],flush=True)
    s=out['summary']
    print('disabled',s['disabled'],'out_of_window',s['outside'],'max_age_rtt_ms',s['max_age_plus_rtt_ms'])
    print('last',rows[-1]['q'])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--read-sleeping-ref',action='store_true')
    parser.add_argument('--samples',type=int,default=300,choices=range(2,601),metavar='2..600')
    args=parser.parse_args()
    if args.read_sleeping_ref:sample(args.samples)
    else:print('未选择实机只读采样，未连接设备。')
