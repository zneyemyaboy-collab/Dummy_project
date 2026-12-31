"""Explicit power transition, independent of ROS trajectory execution."""
import sys, time, json, argparse, datetime
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/"src/dummy_driver"))
from dummy_driver.ref_native import usb_device
from dummy_driver.ref_switch import transition_once

def main():
    ap=argparse.ArgumentParser(description="现场确认后单次切换使能，必须提供本轮主控目标实测凭证。")
    mode=ap.add_mutually_exclusive_group(required=True)
    mode.add_argument("--enable-rest-confirmed",action="store_true")
    mode.add_argument("--disable-supported-confirmed",action="store_true")
    ap.add_argument("--proof",type=Path,required=True)
    ap.add_argument("--record",type=Path,required=True)
    args=ap.parse_args()
    on=args.enable_rest_confirmed
    proof=json.loads(args.proof.read_text(encoding='utf8'))
    ts=datetime.datetime.fromisoformat(proof[-1]['time']).timestamp()
    record=dict(enable=on,confirmed=False,trigger_attempted=False,ack=False)
    if not -10<time.time()-ts<60:raise RuntimeError("调试读数过期")
    with args.record.open("x",encoding="utf8") as fp:
        try:
            with usb_device(transition=on) as dev:
                record['evidence_age_s']=round(time.time()-ts,3)
                if not -10<record['evidence_age_s']<60:raise RuntimeError("已超过现场核查窗口")
                result=transition_once(dev,on,proof,confirmed=True,log=record)
                print("状态已确认",result,"观测帧",len(record['feedback']),flush=True)
        except BaseException as exc:
            record['error']=repr(exc)
            print('切换结果',record['trigger_attempted'],record['ack'],record.get('feedback',[None])[-1:],flush=True)
            raise
        finally:
            json.dump(record,fp,ensure_ascii=False)
if __name__=="__main__":
    main()
