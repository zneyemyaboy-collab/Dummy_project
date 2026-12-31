"""Rebuild the observation-only REF in a separate, empty staging tree. No device I/O."""
from pathlib import Path
import sys,hashlib,json,shutil,runpy,os,datetime
HERE=Path(__file__).resolve().parent
R=HERE.parent
sys.path.insert(0,str(R/'ref'))
import prepare
assert prepare.ORIGINAL.resolve()==(R.parent/'K230_Dummy_USB/firmware/dummy-ref-core-fw').resolve()
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def sources():
    files=['firmware/bcan_controller.hpp','firmware/bcan_wire.hpp','ref/prepare.py','ref/bcan_profile.hpp','ref/bcan_ref.cpp','ref/bcan_ref.hpp','ref/host.py','ref/expected_descriptor.json','firmware/test/run.py','firmware/test/control_test.cpp','firmware/test/dispatcher.cpp']
    return {n:sha(R/n)for n in files}
def run():
    W=R/'work/source_audit'/('observer_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    W.mkdir(exist_ok=False)
    before=sources()
    for n in before:
        f=W/n;f.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(R/n,f)
        assert sha(f)==before[n]
    (W/'reports').mkdir();(W/'work/logs').mkdir(parents=True)
    locks=['output/firmware/BCAN-REF-observe.bin','output/calibration/28D-blank.json']
    hashes={f:sha(R/f)for f in locks}
    original=json.loads((R/'reports/ref-inputs.json').read_text('utf8'))
    diffs=[name for name,old in original.items() if sha(prepare.ORIGINAL/name)!=old]
    print('Baseline files checked',len(original),'drift',diffs,'scratch',W.name,flush=True)
    prepare.R=W;prepare.SRC=W/'work/ref-source';prepare.BUILD=W/'work/ref-build';prepare.DEST=W/'output/firmware'
    prepare.prepare('observe',None)
    assert 'bool writes=false' in (prepare.SRC/'Robot/instances/bcan_profile.hpp').read_text('utf8')
    prepare.build('observe')
    runpy.run_path(str(W/'firmware/test/run.py'),run_name='__main__')
    assert before==sources() and all(sha(R/f)==old for f,old in hashes.items())
    selftest=json.loads((W/'reports/tests.json').read_text('utf8'))
    info=json.loads((W/'reports/ref-observe.json').read_text('utf8'))
    assert info['arm_writes_blocked'] and info['gripper_writes_blocked'] and not info['real_hardware']
    assert not selftest['on_hardware']
    unchanged=info['sha256']==hashes[locks[0]]
    result=dict(rebuild='observe only, no programmer',scratch=W.name,changed_original_inputs=diffs,application_sha256=before,
        initial=hashes,source_inputs=json.loads((W/'reports/ref-inputs.json').read_text('utf8')),image=info,
        matches_previously_built_byte_for_byte=unchanged,tests=selftest,hardware_connected=False)
    (HERE/'rebuild.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),'utf8')
    print('Same executable from clean build:',unchanged,flush=True)
if __name__=='__main__':run()
