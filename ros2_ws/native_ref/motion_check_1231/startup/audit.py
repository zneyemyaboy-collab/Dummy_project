"""本地验收。不加载 USB、控制器会话或仿真引擎。"""
from pathlib import Path
from hashlib import sha256
import json

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
RELEASE=HERE.parent/'rearm'
def read(p):
    return json.loads(p.read_bytes())
def digest(p):
    return sha256(p.read_bytes()).hexdigest()

def audit():
    if not __debug__: raise RuntimeError('请使用默认 Python 检查模式')
    old=read(RELEASE/'validation.json')
    for path,stamp in old['files'].items():
        if path.startswith(('K230_Dummy_USB/firmware/','ros2_ws/src/')):
            assert digest(ROOT/path)==stamp,path
    release=read(RELEASE/'flash.json')
    new=read(HERE/'candidate_build.json')
    assert new['baseline_sha256']==release['sha256']==digest(RELEASE/'REF-rest-hold.bin')
    assert digest(HERE/'rest_start.h')==new['overlay'] and new['installed_source_unchanged']
    assert new['candidate_sha256']!=new['baseline_sha256']
    assert set(read(HERE/'guard_test_result.json'))=={'-O2','-Ofast'}
    observed=read(HERE/'last_read.json')
    assert len(observed['rows'])==40
    for row in observed['rows']:
        assert row['age_ms']+row['rtt_ms']<25 and row['flags']==row['state']==row['fault']==0
        windows=((-0.1,.1),(-78.2,-74.95),(179.95,183.1),(-.15,.15),(-.15,.15),(-.5,.5))
        assert len(row['q'])==6
        assert [i+1 for i,(a,(lo,hi)) in enumerate(zip(row['q'],windows)) if not lo<=a<=hi]==[1,4,5,6]
        assert -78.2<=row['q'][1]<=-74.95 and 179.95<=row['q'][2]<=183.1
    hist=read(HERE.parents[1]/'commission/enable.json')
    q=read(HERE/'review.json')
    raw=[(((r['tick']-hist['before']['tick'])&0xffffffff)/1e6,r['q'][5],r['flags']) for r in hist['feedback']]
    assert len(raw)==241 and next(t for t,v,f in raw if f&0x7e00==0x7e00)==.935
    assert abs(raw[20][1]-.1688)<1e-9 and raw[-1][0]==10.988
    assert not abs(raw[-7][1])<.1 and all(abs(r[1])<.1 for r in raw[-6:])
    assert q['gate']['source_pose']=='rejected' and not q['physical_enable']
    assert round(q['original_J6']['peak_reference_deg_s'],2)==177.12
    assert q['real_log']['delayed_s']==10.053
    compare=read(HERE/'comparison.json')
    assert compare['offline_only'] and not compare['physical_authorization']
    for s in compare['checks']:
        assert s['clean_cases']==111 and s['fault_cases']==16 and len(s['stop_reasons'])==16
        assert 'MODEL_COMPLETE' not in s['stop_reasons']
        assert s['complete_s']==[12.795,12.815] and s['measured_tail_stress_s']==[22.848,22.868]
        assert max(s['peak_driver_deg_s'][3:])<=1 and s['peak_driver_deg_s'][0]<=1
    assert read(HERE/'staged.json')['max_driver_reference'][-1]<1.00001
    assert read(HERE/'sensitivity.json')['under_24_with_stress']==0
    geo=read(HERE/'geometry.json')
    assert geo['URDF']==digest(ROOT/'ros2_ws/src/dummy_description/urdf/dummy_v2b_k230.urdf')
    assert geo['SRDF']==digest(ROOT/'ros2_ws/src/dummy_moveit_config/config/dummy_v2_k230.srdf')
    for name,d in read(HERE/'mesh_distance.json')['runs'].items():
        assert len(geo[name]['projected_min_separation_mm_at_samples'])==24
        assert not geo[name]['unresolved'] and not d['unresolved'] and d['minimum_sampled_mesh_distance_mm']>0
        assert d['samples']==geo[name]['samples'] and d['time_at_min_s']==0
    assert (HERE/'回位复核.html').is_file()
    print('PASS  已刷版本、原主控源码和使能检查文件校验值一致')
    print('PASS  实机 40 帧、历史 241 帧、仿真双编译、超时、保护、ROS 几何记录复核')
    print('实机结果为失能、起始姿态拒绝。没有生成任何执行许可。')
if __name__=='__main__':audit()
