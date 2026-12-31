"""收集实测、历史和模拟证据，各自独立统计。不会打开任何设备。"""
from pathlib import Path
from datetime import datetime
import json
import math
import statistics
from logic_lab import HERE,ROOT,WORK,OUT,LAB,PC,check_sources,read,save,digest,need
from record_check import START, REST

def observation():
    files=sorted(OUT.glob('ref_*.json'))
    successful=[p for p in files if read(p)['completed']]
    need(len(successful)>0,'no complete read-only sample')
    p=successful[-1]
    data=read(p)
    rows=data['rows']
    need(data['completed'] and data['requested']==len(rows) and len(rows)>=2,'incomplete data')
    need(all(r['flags']==0 and r['fault']==0 and r['state']==0 and r['age_ms']+r['rtt_ms']<25 for r in rows),'feedback issue')
    gaps=[(b['received_ns']-a['received_ns'])*1e-6 for a,b in zip(rows,rows[1:])]
    intervals=[((b['tick']-a['tick'])&0xffffffff)/1000 for a,b in zip(rows,rows[1:])]
    need(min(gaps)>0 and min(intervals)>0 and max(intervals)<1000,'time discontinuity')
    report=data['summary'].copy()
    report['file']=p.name
    report['sha256']=digest(p)
    report['median_sample_gap_ms']=round(statistics.median(gaps),4)
    report['longest_sample_gap_ms']=round(max(gaps),4)
    report['largest_age_plus_rtt_ms']=max(r['age_ms']+r['rtt_ms'] for r in rows)
    report['observed_no_fault']=True
    report['signals_change_over_sample_deg']=[round(max(x)-min(x),7) for x in zip(*(r['q'] for r in rows))]
    report['stable_outside']=['J'+str(i+1) for i,(lo,hi) in enumerate(START)
        if all(not lo<=r['q'][i]<=hi for r in rows)]
    # Distinguish the availability of host-side reports from real bus visibility.
    report['wire_timing_confirmed']=False
    report['individual_board_binary_checked']=False
    report['physical_load_checked']=False
    report['independent_estop_checked']=False
    return report

def old_motion():
    pos=HERE.parents[1]/'commission'
    old=read(pos/'enable.json')
    j1=read(pos/'j1-result3.json')
    need(old['confirmed'] and old['trigger_attempted'] and old['ack'] and not j1['simulated'],'historical trial')
    series=[old['before']]+old['feedback']
    t0=series[0]['tick']
    def seconds(s):return ((s['tick']-t0)&0xffffffff)*.000001
    achieved=next(r for r in series if r['flags']&0x7e00==0x7e00)
    stable=0
    first_stable=None
    def distances(q,t):return [abs(x-y) for x,y in zip(q,t)]
    for a,b in zip(series,series[1:]):
        ok=(b['flags']&0x7e00==0x7e00 and max(distances(b['q'],REST))<.1 and
            max(distances(a['q'],b['q']))<.03 and b['age_ms']<25)
        stable=stable+1 if ok else 0
        if first_stable is None and stable>=6 and seconds(b)>=1.5:first_stable=seconds(b)
    def span(rows):
        windows=[((b['tick']-a['tick'])&0xffffffff)/1e6 for a,b in zip(rows,rows[1:])]
        need(min(windows)>0,'non-increasing ticks')
        return dict(samples=len(rows),seconds=round(sum(windows),6),median_period_ms=round(statistics.median(windows)*1000,3),
            max_gap_ms=round(max(windows)*1000,3),
            max_abs_interval_dps=[round(max(abs(b['q'][i]-a['q'][i])/dt for a,b,dt in zip(rows,rows[1:],windows)),5) for i in range(6)],
            range_deg=[round(max(c)-min(c),6) for c in zip(*(r['q'] for r in rows))])
    need(first_stable is not None,'no six-sample stable result')
    return dict(kind='previous_controller_feedback_only',enable_sha256=digest(pos/'enable.json'),
        j1_sha256=digest(pos/'j1-result3.json'),enable=span(series),prior_j1=span(j1['samples']),
        first_all_flags_s=round(seconds(achieved),6),wrist_at_first_flag_deg=achieved['q'][-1],
        first_6_stable_s=round(first_stable,6),has_raw_CAN=False,has_independent_sensor=False,
        limits='Controller report intervals only, not peak physical velocity. No fresh approval.')

def device_snapshot():
    dev=json.loads((OUT/'devices.json').read_bytes())
    family=[x['id'] for x in dev['inventory'] if x['parent']]
    need(family.count('VID_1209&PID_0D32')==1 and family.count('VID_1209&PID_ABD1')==2,'inventory changed')
    return dict(timestamp=dev['checked'],ref=family.count('VID_1209&PID_0D32'),
                debug=family.count('VID_0483&PID_3748'),k230=family.count('VID_1209&PID_ABD1'),
                ch342=family.count('VID_1A86&PID_55D2'),
                independent_drive_bench='not_identified',can_recorder='not_identified',
                limitation='Windows 枚举不能排除电脑未连接的仪器或自定义设备。')

def compare():
    logic=read(OUT/'drive_logic.json')
    sweep=read(OUT/'sweeps.json')
    need(logic['source']==check_sources(),'controller source not current')
    need(logic['matched']==len(logic['table'])==92 and logic['mismatches']==0,'model manifest')
    need(sweep['checked']==len(sweep['cases'])==48,'replay count')
    need(sweep['ref_trace_sha256']==digest(LAB/'virtual_feedback.json'),'wrong M4 reference records')
    profiles={}
    for profile in (35,42):
        loc=PC/f'm{profile}'
        need(digest(loc/'logic-only.elf')==logic['models'][str(profile)]['elf'],'test ELF differs')
        need(digest(loc/'desktop-model.exe')==logic['models'][str(profile)]['host'],'test host differs')
        samples=[x for x in logic['table'] if x['profile']==profile]
        base={x['case']:x for x in samples if x['gap_ms']==5}
        latency={}
        for name in ('cold','positive_memory','negative_memory'):
            latency[name]=[dict(gap_ms=x['gap_ms'],computed_before_position=x['demand_before_peak'],
                nonzero_before_position=x['nonzero_before']>0) for x in sorted(samples,key=lambda x:x['gap_ms']) if x['case']==name]
        gap=base['historical_small_gap']
        profiles[str(profile)]=dict(latency=latency,
            old_velocity_mode=base['cold']['mode_first']==2,
            prior_target_carryover=all(base[k]['nonzero_before']>0 for k in ('positive_memory','negative_memory')),
            position_alone_selects_position_mode=base['unexpected_position']['mode_final']==1,
            post_stop_returned_to_position=bool(base['late_position']['enable_after_stop']),
            post_stop_nonzero=bool(base['late_position']['remaining_demand']),
            no_change_after_stop_case=not base['explicit_stop']['remaining_demand'],
            stale_output_after_3000ms=bool(base['long_silence']['remaining_demand']),
            repeated_switch_left_position_mode=base['duplicate_enable']['mode_final']==2,
            first_response_flag=gap['reply_before_first_tick'],
            sensor_steps_off_target_at_done=gap['feedback_error_at_finish'],
            finished_with_locked_encoder=gap['observed_finish_with_error']>0,
            stalled_test_overload=base['long_silence']['status_final']==3,
            no_calibration_no_output=base['uncalibrated']['status_final']==5 and not base['uncalibrated']['n_nonzero'])
    groups={}
    for row in sweep['cases']:groups.setdefault(row['case'],[]).append(row)
    groupSummary={}
    for case,rows in groups.items():
        rows.sort(key=lambda x:x['axis'])
        need([r['axis'] for r in rows]==[1,2,3,4,5,6],'axis grouping')
        groupSummary[case]=dict(
           after_first_inhibit_tick=[r['after_first_tick'] for r in rows],
           false_finish_frames=[r['false_done'] for r in rows],first_errors=[r['first_error_deg'] for r in rows],
           late_references=[r['trailing_position_frames'] for r in rows],
           peaks_dps=[r['peak_planner_deg_s'] for r in rows],
           trip_ticks=[r['first_fault'] for r in rows],
           sleep_ticks_from_trip=[r['first_sleep_tick']-r['first_fault'] if r['first_sleep_tick']>=0 else None for r in rows],
           nonzero_after_sleep=[r['nonzero_after_sleep'] for r in rows])
    return dict(cpu_cases=logic['matched'],axis_replays=sweep['checked'],profiles=profiles,summary=groupSummary)

def summarize():
    a=observation()
    capture=next(OUT.glob('ref_*.json'))
    pair=read(OUT/'coupled.json')
    need(pair['position_rows']['captured_rows']==len(read(capture)['rows']) and not pair['position_rows']['fresh_stationary_replay_accepted'],'qualifier')
    info=dict(devices=device_snapshot(),physical=a,history=old_motion(),models=compare(),
         paired=[{k:v for k,v in row.items() if k!='trace'} for row in pair['cases']],
         hardware_release=False,reason='缺独立台架实测，原有角度准入仍拒绝。')
    save(OUT/'summary.json',info)
    print('physical',a['samples'],a['stable_outside'],a['largest_age_plus_rtt_ms'],flush=True)
    print('old motion',info['history']['first_all_flags_s'],info['history']['first_6_stable_s'])
    print('offline only',info['models']['cpu_cases'],info['models']['axis_replays'],len(info['paired']))
    return info
if __name__=='__main__':summarize()
