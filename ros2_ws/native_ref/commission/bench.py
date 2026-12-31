"""Read native state only. Report USB timing and controller ticks separately."""
import argparse, time, statistics, json
from pathlib import Path
from dummy_driver.ref_native import usb_device
from dataclasses import asdict

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("output",type=Path)
    ap.add_argument("--seconds",type=int,default=60, choices=range(5,121))
    a=ap.parse_args()
    rows=[]
    with usb_device() as dev:
        start=time.monotonic()
        power=dev.power()
        before=dev.counters()
        while time.monotonic()-start<a.seconds:
            t=time.monotonic()
            s=dev.snapshot()
            rows.append(dict(**asdict(s),elapsed=round(time.monotonic()-start,6),
                             rtt=round(dev.rtt_ms,3)))
            if s.flags&511 or s.state or s.fault:break
            time.sleep(max(0,.02-(time.monotonic()-t)))
        after=dev.counters()
    vals=sorted(r["rtt"] for r in rows)
    gaps=[round((b['elapsed']-a['elapsed'])*1000,3) for a,b in zip(rows,rows[1:])]
    ticks=[((b['tick']-a['tick'])&0xffffffff)/1000 for a,b in zip(rows,rows[1:])]
    res=dict(count=len(vals),seconds=rows[-1]['elapsed'],power=power,counters=[before,after],
             median=statistics.median(vals),p99=vals[int(len(vals)*.99)],maximum=max(vals),
             age_max=max(r['age_ms'] for r in rows),over25=sum(r['age_ms']+r['rtt']>=25 for r in rows),
             pc_gap_ms=max(gaps,default=None),mcu_gap_ms=max(ticks,default=None),end=rows[-1])
    print(json.dumps(res),flush=True)
    a.output.write_text(json.dumps(dict(summary=res,rows=rows)),encoding="utf8")
if __name__=="__main__":main()
