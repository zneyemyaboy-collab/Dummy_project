"""在临时目录提供两份原始参考输入，使用相同用例核对 Ubuntu 已部署的软件。"""
import base64,hashlib,json,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/"tools"))
from deploy_ubuntu import guest

SCRIPT=r'''
from pathlib import Path
import tempfile,base64,sys,hashlib,json,shutil,subprocess,os
root=Path.home()/"DummyStudioX"
payload=json.load(sys.stdin)
assert root.is_dir() and (root/".studio-files.json").exists()
with tempfile.TemporaryDirectory(prefix=".test-refs-",dir=root) as tmp:
    t=Path(tmp)
    tests=t/"DummyStudioX"/"tests"
    tests.mkdir(parents=True)
    for name in ("test_offline.py","test_observation.py","test_trial.py"):
        shutil.copyfile(root/"tests"/name,tests/name)
    for name in ("K230_Dummy_USB/canmv/dummy_kinematics.py","K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json"):
        sha,raw=payload[name]
        data=base64.b64decode(raw)
        assert hashlib.sha256(data).hexdigest()==sha
        if name.endswith(".json"):
            assert data==(root/"dummy_studio/refsim/offline_descriptor.json").read_bytes()
        file=t/name
        file.parent.mkdir(exist_ok=True,parents=True);file.write_bytes(data)
    res=subprocess.run([sys.executable,"-B","-m","unittest","discover","-s",str(tests),"-p","test_*.py","-v"],
                       cwd=root,env=dict(os.environ,OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1"),capture_output=True,timeout=160)
    text=res.stderr.decode("utf8","replace")
    if res.returncode!=0 or "skipped" in text:raise AssertionError(text[-850:])
    assert "test_firmware_equivalence" in text and "test_session" in text
    print(json.dumps(dict(input_sha={k:v[0] for k,v in payload.items()},tests=text.splitlines(),skipped=0,scope="offline references")))
'''
if __name__=="__main__":
    table={}
    for source in ["K230_Dummy_USB/canmv/dummy_kinematics.py","K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json"]:
        data=(ROOT.parent/source).read_bytes()
        table[source]=[hashlib.sha256(data).hexdigest(),base64.b64encode(data).decode("ascii")]
    result=guest(SCRIPT,payload=json.dumps(table).encode(),timeout=195)
    report=json.loads(result.stdout)
    (ROOT/"review/linux_full.json").write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding="utf8")
    print(report["tests"][-4:])
