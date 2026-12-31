"""Check the saved evidence with the Python standard library only."""
from build_lab import (HERE,PREV,ROOT,WORK,IMAGE,ELF,BASE_DIGEST,RELEASE,digest,read,
                       need,write,protect,ADDED)
import json
import math

def verify(check_local=False):
    # Never import a motion or USB module.
    protect()
    if not __debug__:raise RuntimeError('Run without -O')
    fw=read(HERE/'firmware_audit.json')
    host=read(HERE/'host_results.json')
    arm=read(HERE/'arm_results.json')
    path=read(HERE/'integration_arm.json')
    data=read(HERE/'virtual_feedback.json')
    need(fw['original_bin']==BASE_DIGEST and fw['bin_sha256']!=BASE_DIGEST,'release identity')
    need(fw['elf_and_hex_match'] and fw['base_matches_release'] and fw['mailbox_retry_removed'],'binary checks')
    need(not fw['physical_device_used'] and not fw['hal_transmit_linked'] and fw['can_silent_interfaces']==2,'TX checks')
    need(fw['tx_pins_configured_as_inputs']==['PB9','PB13'] and fw['serializer_sink']['mapped_peripherals']==0,'pin checks')
    need(fw['sections']['FLASH']==fw['bytes'] and fw['sections']['RAM']<131072 and fw['sections']['CCMRAM']<=65536,'capacity')
    for f in ADDED:
        src=(PREV if f=='rest_start.h' else HERE)/f
        need(digest(src)==fw['code'][f],f)
    need(arm['bin_sha256']==fw['bin_sha256']==path['bin_sha256'],'mismatched BIN evidence')
    need(arm['elf_sha256']==fw['elf_sha256']==path['elf_sha256'],'mismatched ELF evidence')
    if check_local:
        need(digest(IMAGE)==fw['bin_sha256'] and digest(ELF)==fw['elf_sha256'],'stale build')
        need(digest(WORK/'model_events.bin')==arm['input_sha256'],'stale replay inputs')
    for item in host['results'].values():
        need(item['archived_positions_refused']==140,'recorded angle cases')
        need(item['batch']==164 and 1.5<=item['fastest']<=item['slowest']<24,'normal test group')
        need(item['peak_norm']<=.8 and item['max_ref_norm']<=.8,'normalized rate')
        need(item['synthetic_rejections']+140==item['rejected_requests']==sum(arm['denied_cases'].values()),'rejection counts')
        need(item['injected_fault_scenarios']+1==item['latched_fault_cases']==sum(arm['fault_cases'].values()),'fault counts')
        need(item['hold_s']>=1.5 and item['frames']==path['frames_checked'],'hold indication')
        need(len(item['axes'])==6 and item['axes'][-1]['peak_planner_dps']<=1.,'J6 model')
    need(arm['discrete_mismatches']==0 and arm['max_abs_float_difference']<=1.e-5 and
         arm['method_calls']==sum(arm['methods']) and arm['trace_updates']==sum(arm['mode_counts']),'target comparison')
    need(path['max_tick_reference_difference']<.0001 and not path['latest_pose_accepted'],'application replay')
    need(path['physical_enable_bit_assertions']==0 and path['bus_errors']==0,'application isolation')
    need(set(path['cases'])=={'feedback_loss','peer_loss','truncated','immobile','target_drift','repeat_enable'},'application faults')
    rows=data['ticks']
    need(data['offline_only'] and len(rows)==path['frames_checked'] and rows[0]['us']==5000,'timeline')
    need(set(r['phase'] for r in rows)=={2,3,4,5},'missing state')
    need([r['phase'] for r in rows]==sorted(r['phase'] for r in rows),'bad order')
    need(all((b['us']-a['us'])==5000 for a,b in zip(rows,rows[1:])),'tick interval')
    peak=0
    for a,b in zip(rows,rows[1:]):
        peak=max(peak,math.dist(a['virtual_ref_deg'],b['virtual_ref_deg'])*200)
    need(peak<=.8 and rows[-1]['fresh_votes']==6 and rows[-1]['confirmed'] and not any(r['confirmed'] for r in rows[:-1]),'settling checks')
    need(rows[-1]['us']==1845000 and rows[-1]['virtual_ref_deg']==[0,-75,180,0,0,0],'example')
    for r in rows:
        need(r['virtual_ref_deg'][1:3]==[-75.,180.], 'backstop legality')
        if r['phase']==2:
            for j in [0,3,4,5]:
                need(abs(r['virtual_ref_deg'][j]-host['initial'][j])<=.0001,'jump in first phase')
    need(all(r['all_drive_flags'] and max(abs(v-g) for v,g in zip(r['simulated_input_deg'],[0,-75,180,0,0,0]))<.1
             for r in rows[-41:]),'end stability')
    need(digest(ROOT/'ros2_ws/src/dummy_driver/dummy_driver/ref_switch.py')==
         read(RELEASE/'validation.json')['files']['ros2_ws/src/dummy_driver/dummy_driver/ref_switch.py'],'gate changed')
    print('PASS: ARM isolation + linked methods + virtual CAN input + 369 ticks + upper bounds + frozen historical rejection')
    print('Offline only. No action has been released to a drive.')

if __name__=='__main__':verify()
