"""Static interactive report of logged observations and model results. No hardware."""
from motor_model import HERE,WORK,read
import json

def main():
    series=read(WORK/'measured_timing.json')
    seq=read(HERE/'review.json')
    shared=read(HERE/'comparison.json')
    geo=read(HERE/'geometry.json')['shared_trace']
    mesh=read(HERE/'mesh_distance.json')['runs']['shared_trace']
    snapshot=read(HERE/'last_read.json')['summary']
    assert snapshot['samples']==40 and snapshot['disabled']
    assert snapshot['outside']==['J1','J4','J5','J6']
    assert len(series)==241 and series[-1][0]==10.988 and min(x[1] for x in series)>.05
    assert geo['samples']==641 and round(geo['camera_origin_shift_mm'],1)==8.8
    assert round(mesh['minimum_sampled_mesh_distance_mm'],2)==3.72
    assert not shared['physical_authorization'] and not seq['physical_enable']
    assert seq['real_log']['delayed_s']==10.053
    assert max(seq['stress_only_staged_plus_measured_tail_s'])==28.013
    assert shared['checks'][0]['measured_tail_stress_s'][1]==22.868
    assert seq['gate']['source_pose']=='rejected'
    rows=''
    for r in snapshot['axes']:
        if r['inside']:continue
        rows+=f'<tr><td>{r["axis"]}</td><td>{r["angle"]:.4f}°</td><td>{r["low"]:.2f}° 至 {r["high"]:.2f}°</td><td class="red">{r["outside_samples"]}/40</td></tr>'
    bars=''
    for i,secs in enumerate((read(HERE/'staged.json')['duration_s'][1],shared['checks'][0]['complete_s'][1])):
        y=25+49*i
        name=['逐轴回位','共享速率'][i]
        x=121
        w=24*secs
        b=10.053*24
        bars+=f'<text x="0" y="{y+19}">{name}</text><rect x="{x}" y="{y}" width="{w}" height="29" fill="#147869"/><rect x="{x+w}" y="{y}" width="{b}" height="29" fill="#bad8d5"/><text x="{x+w-12}" y="{y+20}" style="fill:white" text-anchor="end">{secs:.3f} 秒</text><text x="{x+w+b+10 if i==0 else x+w+b-10}" text-anchor="{"start" if i==0 else "end"}" y="{y+20}" style="fill:#10333e;font-weight:600">{secs+10.053:.3f} 秒</text>'
    line='M'+' L'.join(f'{61+824*r[0]/10.988:.2f} {27+(.2-r[1])*940:.2f}' for r in series)
    mobile='M'+' L'.join(f'{44+317*r[0]/10.988:.2f} {19+(.2-r[1])*900:.2f}' for r in series)
    ticks=''.join(f'<text x="{61+824*s/10.988:.2f}" y="193">{s} 秒</text>' for s in (0,2,4,6,8,10))
    html=(HERE/'report.template').read_text(encoding='utf8')
    for key,val in dict(ROWS=rows,PEAK=f"{snapshot['max_age_plus_rtt_ms']:.2f}",
                         TIME=snapshot['end'].split('T')[1][:8]+'（电脑时间）',
                         TICKS=ticks,SERIES=line,MOBILELINE=mobile,BARS=bars,DATA=json.dumps(series,separators=(',',':'))).items():
        html=html.replace('%%'+key+'%%',val)
    assert '%%' not in html and 'fetch(' not in html and 'http' not in html
    (HERE/'回位复核.html').write_text(html,encoding='utf8')
if __name__=='__main__':main()
