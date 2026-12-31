"""Generate a local read-only HTML evidence review. No embedded live connections."""
from logic_lab import HERE,OUT,need,read
from record_check import REST
from datetime import datetime
import json

def render():
    info=read(OUT/'summary.json')
    source=info['physical']
    base=read(OUT/'coupled.json')
    revised=read(OUT/'coupled_veto.json')
    need(info['models']['cpu_cases']==92 and info['models']['axis_replays']==48,'review counts first')
    need(not info['hardware_release'] and not revised['physically_verified'],'scope')
    need(len(base['cases'])==len(revised['cases'])==7,'coupled traces')
    pre={x['mode']:x for x in base['cases']}
    new={x['mode']:x for x in revised['cases']}
    trace=new['normal']['trace']
    curves={}
    for j in (1,3,5):
        case='fixed_J'+str(j+1)
        old=pre[case]
        fixed=new[case]
        other={s['time_us']:s for s in fixed['trace']}
        samples=[]
        for s in trace:
            b=other.get(s['time_us'])
            if b is None or s['observed_joint_deg'] is None or b['observed_joint_deg'] is None:continue
            samples.append([s['time_us'],round(abs(s['observed_joint_deg'][j]-REST[j]),6),
                            round(abs(b['observed_joint_deg'][j]-REST[j]),6)])
        need(len(samples)>90 and fixed['fault_us'] and not fixed['hold_us'],'incomplete data')
        curves[j]={'old':[old['hold_us'] or old['fault_us'],bool(old['hold_us'])],
                   'newer':[fixed['fault_us'],False],'rows':samples}
    html=(HERE/'report.template').read_text('utf8')
    poses=''.join(f"<tr><td>{r['axis']}</td><td>{r['angle']:.4f}°</td><td>{r['low']:.2f}° 至 {r['high']:.2f}°</td><td class='emph'>{r['outside_samples']} / {source['samples']}</td></tr>"
                  for r in source['axes'] if r['outside_samples'])
    end=read(OUT/'closing_read.json')
    need(end['summary']['samples']==20 and end['summary']['disabled'],'closing sample')
    need(read(OUT/'reproduction.json')['matched_joint_histories'],'reproduction')
    vals=dict(LAST=datetime.fromisoformat(end['summary']['end']).strftime('%H:%M:%S'),COUNT=source['samples'],WHEN=datetime.fromisoformat(source['end']).strftime('%Y-%m-%d %H:%M:%S'),
              AGE=round(source['max_age_plus_rtt_ms'],2),DURATION=round(source['seconds'],2),POSE=poses,
              PERIOD=round(source['median_sample_gap_ms'],2),
              CURVES=json.dumps(curves,allow_nan=False,separators=(',',':')))
    for k,v in vals.items():html=html.replace('%%'+k+'%%',str(v))
    need('%%' not in html and all(s not in html for s in ('fetch(','navigator.usb','navigator.serial','http:','https:','WebSocket')),
         'not self contained')
    (HERE/'台架预检.html').write_text(html,encoding='utf8')
if __name__=='__main__':render()
