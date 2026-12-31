"""Offline evidence audit. Reads only existing files. This script has no hardware actions."""
import json
import hashlib
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
from logic_lab import WORK, OUT, RUN
LAB=HERE.parent/'ref_return_lab'

def need(ok,why):
    if not ok:raise RuntimeError(why)
def get(p):
    return json.loads(p.read_bytes())
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def audit(build=False):
    s=get(OUT/'summary.json')
    a=s['physical']
    rec=OUT/a['file']
    need(rec.resolve().is_relative_to(OUT) and digest(rec)==a['sha256'],'REF log')
    r=get(rec)
    need(r['completed'] and r['requested']==len(r['rows'])==300 and a['disabled'],'REF sample count')
    need(not r['can_capture'] and not r['drive_firmware_identified'] and not r['load_test'],'claim scope')
    need(all(x['flags']==x['fault']==x['state']==0 and x['age_ms']+x['rtt_ms']<25 for x in r['rows']),'unsafe or stale REF data')
    need(a['stable_outside']==['J1','J4','J5','J6'] and not s['hardware_release'],'start window')
    need(s['devices']['ref']==1 and s['devices']['can_recorder']=='not_identified','hardware identity')
    need(not s['history']['has_independent_sensor'] and s['history']['first_all_flags_s']==.935
         and s['history']['first_6_stable_s']==10.988,'previous motion context')
    for name,checksum in [('enable.json',s['history']['enable_sha256']),('j1-result3.json',s['history']['j1_sha256'])]:
        need(digest(HERE.parents[1]/'commission'/name)==checksum,'historical source')
    for path,stamp in get(HERE.parent/'rearm/validation.json')['files'].items():
        if path.startswith(('K230_Dummy_USB/firmware/','ros2_ws/src/')):
            need(digest(ROOT/path)==stamp,'production change: '+path)
    raw=get(OUT/'drive_logic.json')
    need(raw['matched']==len(raw['table'])==92 and raw['mismatches']==0 and not raw['physical_devices_opened'],'model matrix')
    for variant in ('35','42'):
        path=ROOT/f'dummy-auk/dummy-auk/firmware/dummy-{variant}motor-fw'
        for name,expected in raw['source'][variant].items():
            need(digest(path/name)==expected,'driver source changed')
        if build:
            need(digest(WORK/'drive_models'/('m'+variant)/'logic-only.elf')==raw['models'][variant]['elf'],'vectorless test build')
        rows=[x for x in raw['table'] if x['profile']==int(variant)]
        key={x['case']:x for x in rows if x['gap_ms']==5}
        need(len(rows)==46 and all(not x['unexpected_io'] and not x['real_shift'] for x in rows),'emulated drive')
        need(key['late_position']['first_sleep_after_stop']>=0 and key['late_position']['enable_after_stop']
             and key['late_position']['remaining_demand']!=0,'late frame must reproduce')
        need(key['cold']['nonzero_before']==0 and all(key[n]['nonzero_before']>0 for n in ('positive_memory','negative_memory')),'entry mode')
        need(key['long_silence']['remaining_demand']!=0 and key['long_silence_protected']['remaining_demand']==0,'silence test')
        need(key['historical_small_gap']['observed_finish_with_error']>0,'finish flag alone not sufficient')
    sweep=get(OUT/'sweeps.json')
    need(sweep['checked']==len(sweep['cases'])==48 and sweep['offline_only'] and not sweep['real_device_samples'],'sweep provenance')
    need(sweep['ref_trace_sha256']==digest(LAB/'virtual_feedback.json'),'M4 recorded input')
    for i in range(1,7):
        rows=[a for a in sweep['cases'] if a['axis']==i]
        need(len(rows)==8 and all(x['samples']==369 and x['real_io']==0 for x in rows),'axis replay')
        for item in rows:
            if item['feedback_mode']>=2:
                need(not item['trailing_position_frames'] and item['command_accepted']==90,'late frame acceptance')
            if item['mock_inhibit']:
                need(item['first_sleep_tick']-item['first_fault']<=1 and item['nonzero_after_sleep']==0,'simulated clamp')
    need(all('10070 checks' in x for x in get(OUT/'monitor_checks.json').values()),'monitor tests')
    initial=get(OUT/'coupled.json');veto=get(OUT/'coupled_veto.json')
    old=get(LAB/'firmware_audit.json')
    vm=get(OUT/'veto_build.json')
    need(vm['old_lab']==initial['ref_image']==old['bin_sha256'] and vm['sha256']==veto['ref_image'],'image versions')
    need(not vm['deployed'] and not vm['hal_tx_linked'] and vm['both_can_silent'],'isolation checks')
    need(digest(HERE/'motion_witness.hpp')==vm['witness'] and digest(HERE/'extra_veto.diff')==vm['change'],'veto source')
    if build:
        need(digest(WORK/'veto/arm/Core-STM32F4-fw.bin')==vm['sha256'],'test build drift')
    for data in [initial,veto]:
        need(len(data['cases'])==7 and not data['hardware_authorized'] and not data['physically_verified'],'fixture scope')
        need(data['position_rows']['captured_rows']==300 and data['position_rows']['virtual_actuator_frames']==0,'no movement')
        need(data['motor_images']=={part:p['elf'] for part,p in raw['models'].items()},'mismatched driver build')
        cases={x['mode']:x for x in data['cases']}
        need(cases['normal']['hold_us']==1850000 and cases['normal']['fault_us'] is None,'normal replay')
        need(cases['fixed_J2']['ref_reason']==19 and cases['fixed_J6']['ref_reason']==19,'blocked motion')
        need(cases['lost_link_observer_only']['ref_reason']==5 and cases['lost_link_with_fixture_inhibit']['ref_reason']==5,'CAN timeout')
        need(cases['lost_peer_with_fixture_inhibit']['ref_reason']==25,'peer timeout')
        need(any(cases['lost_link_observer_only']['simulated_nonzero_after_inhibit']),'hold hazard')
        need(not any(cases['lost_link_with_fixture_inhibit']['simulated_nonzero_after_inhibit']),'mock inhibition')
    need(initial['cases'][6]['hold_us'] is not None and veto['cases'][6]['hold_us'] is None
         and veto['cases'][6]['ref_reason']==19,'small movement regression')
    checks=get(OUT/'veto_checks.json')
    need(checks['rejected_historical']==140 and checks['accepted_corners']==64,'test coverage')
    need(not checks['hardware_release'] and checks['old_holds_after_loss']['still_holding'] and checks['hold_loss']['reason']==23,'post-hold drift')
    need(sum(x['result']=='hold' for x in checks['original_frozen_by_axis'])==3,'old misses')
    need(all(x['result']=='latched' and x['reason']==19 for x in checks['with_veto_frozen_by_axis']),'additional guard')
    need(all('36110 checks' in line for line in get(OUT/'witness_tests.json').values()),'witness edges not verified')
    if not RUN:
        close=get(OUT/'closing_read.json')
        need(len(close['rows'])==20 and close['summary']['disabled'] and
             all(e['flags']==e['state']==e['fault']==0 and e['age_ms']+e['rtt_ms']<25 for e in close['rows']),'invalid closing observations')
        rep=get(OUT/'reproduction.json')
        need(rep['compared_to_archived'] and rep['paired_trajectories']==14 and not rep['board_access']
             and rep['firmware_digests']==[vm['sha256'],vm['sha256']]
             and all(rep[k] for k in ('matched_models','matched_369_sample_sweeps','matched_joint_histories',
                         'matched_supervisor_tests','matched_synthetic_checks','matched_witness_edges','matched_m4_bin')),'reproduction')
    if not RUN and (HERE/'manifest.json').is_file():
        for path,stamp in get(HERE/'manifest.json')['evidence'].items():
            p=HERE/path
            need(p.resolve().is_relative_to(HERE) and digest(p)==stamp,'archive changed: '+path)
    print('PASS  已确认 300 帧实机只读证据；未作带载或物理急停测试。')
    print('PASS  92 组驱动模式对照、48 组回放、两版各 7 组联合仿真。')
    print('PASS  新增判据覆盖六轴冻结；原有 140 个角度拒绝结果保持不变。')
    print('未给出上机许可，未改写现场固件。')

if __name__=='__main__':audit()
