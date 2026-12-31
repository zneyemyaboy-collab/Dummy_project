"""在当前虚拟机执行 Ubuntu 本机版测试。由 Windows 的测试入口经已配置 SSH 调用。"""
from pathlib import Path
import json,sys
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.path.insert(0,str(ROOT/"tools"))
from deploy_ubuntu import guest,deploy

CODE=r'''
import sys,os
from pathlib import Path
import time,subprocess,json,shutil
os.chdir(Path.home()/"DummyStudioX")
sys.path.insert(0,os.getcwd())
from dummy_studio import Dummy,StudioError
from dummy_studio.planner import Planner
import urllib.request
env=dict(os.environ,OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",PYTHONDONTWRITEBYTECODE="1")
test=subprocess.run(["/usr/bin/python3","-B","-m","unittest","discover","-s","tests","-p","test_*.py"],env=env,capture_output=True,timeout=75)
if test.returncode:
    raise RuntimeError(test.stderr.decode("utf-8","replace")[-1600:])
port=18796
p=subprocess.Popen(["bash","start-linux.sh","--port",str(port),"--headless"],env=env,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE)
r=Dummy(port=port,timeout=150)
ready=False
try:
    for i in range(48):
        if p.poll()!=None:raise RuntimeError(p.stderr.read().decode("utf8","replace")[-500:])
        try:
            info=r.info()
            ready=True
            break
        except StudioError:time.sleep(.4)
    assert ready and info["simulation"] and info["ros"]["backend"]=="ubuntu"
    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
    def get(resource):
        return opener.open("http://127.0.0.1:"+str(port)+"/"+resource,timeout=10).read()
    assert b'Dummy Studio X' in get("") and len(get("app.js"))>400000 and len(get("arm.bin"))>1000000
    d=json.loads(next(Path("examples").glob("*.json")).read_text("utf-8"))["program"]
    sample=Dummy(port=port)
    sample.move_j([0,-22,98,-15,63,68]).move_j([-30,-20,108,-5,66,52])
    local=sample.preview(play=False)
    ros=sample._request("ros/start",{})
    sample.engine="moveit"
    planned=sample.preview(play=False)
    assert planned["source"]=="moveit" and planned["duration"]>0
    first=sample._request("events")
    assert first["task"]["points"][1]["q"]==[-30,-20,108,-5,66,52]
    trial=Dummy(port=port,engine="moveit",speed=4.)
    trial.resting().move_j([1.5,-74,179,.5,-.5,.5])
    trajectory=trial.plan()
    with trial.bench() as desk:
        checked=desk.inspect(plan=trajectory)
        if checked["retime"]:checked=desk.inspect(plan=trajectory,retime=True)
        assert checked["ok"],checked["issues"]
        desk.command("load");desk.command("wake");desk.command("enable")
        desk.command("run")
        receipt=desk.wait()["receipt"]
        assert receipt["confirmed"] and receipt["status"]=="success"
        desk.command("disable");desk.command("sleep")
    assert r.info()["observer"] is None and not r.info()["execution_allowed"]
    report=dict(os=sys.platform,python=sys.version.split()[0],initial=info["ros"],status=ros,
                simulated_ref=receipt,retime=checked["scale"],checked=checked["checked"],samples=checked["count"],
                ui_served=True,local=local,planned=planned,tests=test.stderr.decode("utf-8")[-180:].strip(),
                available={v:bool(shutil.which(v)) for v in ["firefox","chromium","xvfb-run","gnome-screenshot","xwd","import"]})
    print(json.dumps(report))
finally:
    try:
        if ready:r._request("ros/stop",{})
    finally:
        p.terminate()
        p.wait(timeout=14)
'''
if __name__=="__main__":
    if "--no-deploy" not in sys.argv:
        deploy()
    response=guest(CODE,timeout=290)
    report=json.loads(response.stdout)
    (ROOT/"review/linux_checks.json").write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps(report,ensure_ascii=False,indent=2))
