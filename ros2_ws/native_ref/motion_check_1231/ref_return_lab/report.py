"""Generate the standalone, local-only review of recorded emulated signals."""
from build_lab import HERE,read,need

def render():
    import json
    h=read(HERE/'host_results.json')['results']['-Ofast']
    a=read(HERE/'arm_results.json')
    i=read(HERE/'integration_arm.json')
    fw=read(HERE/'firmware_audit.json')
    ticks=read(HERE/'virtual_feedback.json')['ticks']
    need(i['phase_first_us']=={'2':5000,'3':1145000,'4':1640000,'5':1845000},'update phase captions')
    need(h['batch']==164 and h['archived_positions_refused']==140 and len(ticks)==369,'update sample counts')
    need(i['elf_sha256']==fw['elf_sha256']==a['elf_sha256'],'mixed builds')
    need(a['discrete_mismatches']==0 and h['peak_norm']<=.8 and round(h['axes'][5]['peak_planner_dps'],4)==.9984,
         'update results text')
    html=(HERE/'report.template').read_text(encoding='utf8')
    rows=[[r['us'],r['phase'],[round(v,8) for v in r['virtual_ref_deg']],
           [round(v,8) for v in r['simulated_input_deg']],r['confirmed']] for r in ticks]
    data={'SIZE':format(fw['bytes'],','),'CALLS':format(a['method_calls'],','),
          'FAULT':str(h['latched_fault_cases']),'CASES':str(a['resets']),
          'DIFF':format(a['max_abs_float_difference'],'.3g'),
          'ROWS':json.dumps(rows,separators=(',',':'),allow_nan=False)}
    for key,v in data.items():
        html=html.replace('%%'+key+'%%',v)
    need('%%' not in html and not any(k in html for k in ('navigator.serial','navigator.usb','WebSocket','fetch(','http:','https:')),
         'report must remain self-contained')
    (HERE/'回位固件验收.html').write_text(html,encoding='utf8')
if __name__=='__main__':render()
