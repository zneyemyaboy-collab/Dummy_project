"""Link a full observer in an isolated copy of the real REF tree; no programmer or motion payload."""
from compare import *
import runpy, datetime
def main():
    if not __debug__:raise RuntimeError('Assertions must be enabled')
    guard=D/'guarded';h=W/'guarded-source';info=json.loads(read(D/'rebuild.json'))
    inputs={**info['application_sha256'],**info['initial']}
    def immutable():
        assert all(sha(P/k)==v for k,v in inputs.items())
    immutable()
    base=P.parent/'K230_Dummy_USB/firmware/dummy-ref-core-fw'
    assert all(sha(base/k)==v for k,v in info['source_inputs'].items())
    tmp=P/'work/source_audit'/('guarded_observer_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    tmp.mkdir(exist_ok=False)
    for n in info['application_sha256']:
        f=tmp/n;f.parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(P/n,f)
    (tmp/'reports').mkdir();(tmp/'work/logs').mkdir(parents=True)
    code=read(tmp/'ref/prepare.py')
    code=once(code,"'bcan_wire.hpp','bcan_profile.hpp'):","'bcan_wire.hpp','grasp_budget.hpp','bcan_profile.hpp'):")
    code=once(code,"'firmware/bcan_wire.hpp'):","'firmware/bcan_wire.hpp','firmware/grasp_budget.hpp'):")
    code=once(code,"def prepare(mode='observe',cfg=None):","""def prepare(mode='observe',cfg=None):
 if mode!='observe' or cfg is not None:raise ValueError('This review is observation-only')""")
    code=once(code,"def build(mode='observe'):","""def build(mode='observe'):
 if mode!='observe':raise ValueError('This review is observation-only')""")
    runner=once(read(tmp/'firmware/test/run.py'),"'bcan_wire.hpp','bcan_controller.hpp'):","'bcan_wire.hpp','bcan_controller.hpp','grasp_budget.hpp'):")
    host=once(read(tmp/'ref/host.py'),'return dict(node=NODE,hw=d[2]&15','result=dict(node=NODE,hw=d[2]&15')
    host=once(host,'class BCANLink:', ''' if d[3]==6:
  # Keep the three octets unassigned on older replies that may omit bootVer.
  result.update(raw_version_block=bytes((d[5],d[4],d[7])).hex(' ').upper(),fw=None,boot=None)
 return result
class BCANLink:''')
    def diff(src,dst,file):
        return ''.join(difflib.unified_diff(src.splitlines(True),dst.splitlines(True),fromfile='a/'+file,tofile='b/'+file))
    whole=read(guard/'contact-review.patch')
    for file,value in [('ref/prepare.py',code),('ref/host.py',host),('firmware/test/run.py',runner),('firmware/test/control_test.cpp',read(h/'explicit_regression.cpp'))]:
        whole+=diff(read(tmp/file),value,file)
    path=guard/'REF-observe-review.patch';write(path,whole)
    for p in (tmp,P):
        run(['git','-C',p,'apply','--check',path])
    run(['git','-C',tmp,'apply',path])
    for nm in ('bcan_controller.hpp','bcan_wire.hpp','grasp_budget.hpp'):
        assert sha(tmp/'firmware'/nm)==sha(h/nm),nm
    assert read(tmp/'ref/prepare.py')==code
    spec=importlib.util.spec_from_file_location('prepare',tmp/'ref/prepare.py')
    mod=importlib.util.module_from_spec(spec);sys.modules['prepare']=mod;spec.loader.exec_module(mod)
    mod.ORIGINAL=base
    for operation in ('arm','bench'):
        for func in [mod.prepare,mod.build]:
            try:func(operation)
            except ValueError as err:assert 'observation-only'in str(err)
            else:raise AssertionError('A motion build was reachable')
    print('Both write-capable build modes rejected before compilation',flush=True)
    mod.prepare('observe',None)
    assert 'bool writes=false' in read(mod.SRC/'Robot/instances/bcan_profile.hpp')
    assert 'uint16_t sourceAgeMs=0' in read(mod.SRC/'Robot/instances/bcan_controller.hpp')
    mod.build('observe')
    runpy.run_path(str(tmp/'firmware/test/run.py'),run_name='__main__')
    res=json.loads(read(tmp/'reports/ref-observe.json'))
    tests=json.loads(read(tmp/'reports/tests.json'))
    assert res['arm_writes_blocked'] and res['gripper_writes_blocked'] and not res['real_hardware']
    assert tests['controller']==json.loads(read(guard/'regression.json'))['explicit_regression']
    assert tests['host_descriptor_crc']==info['tests']['host_descriptor_crc']
    assert tests['host_descriptor_bytes']==info['tests']['host_descriptor_bytes']
    assert json.loads(read(tmp/'reports/ref-inputs.json'))==info['source_inputs']
    report=dict(host_tests=tests,image=res,scratch=tmp.name,mode='observer only',patch_sha256=sha(path),core_patch_sha256=sha(guard/'contact-review.patch'),
        delta_bytes_from_observer=res['bytes']-info['image']['bytes'],motion_binary=False,flashed=False,original_unchanged=True,device_io=False)
    xhost=sys.modules['host']
    for tail in range(256):
        buf=bytearray((tmp/'work/test/ref_samples.bin').read_bytes()[30:])
        buf[3:8]=bytes([6,0,1,0,tail]);buf[24:26]=bytes([254,127]);buf[29]=xhost.crc8(buf[:29])
        seen=xhost.details(bytes(buf))
        assert seen['raw_version_block']==f'01 00 {tail:02X}'and seen['boot']is None and seen['fw']is None and seen['failed_or_missing']
    report['ambiguous_identity_pc_cases']=256
    immutable()
    write(guard/'integration.json',json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('Isolated observer link and tests successful',res['bytes'],res['sha256'],flush=True)
if __name__=='__main__':main()
