"""只编译原隔离回位规划器的桌面测试。所有输入为历史数值或原有虚拟记录，不构造设备连接。"""
import hashlib,json,os,subprocess,shutil
from pathlib import Path
from collections import Counter
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from dummy_studio.motion import ASSETS
from dummy_studio.observation import actual_pose,START_LIMITS

ARCH=ROOT.parent/"ros2_ws/native_ref/motion_check_1231"
LAB=ARCH/"ref_return_lab"
FW=ROOT.parent/"K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances"
WORK=ROOT/"build/ref-gate"
SOURCE=ROOT/"tools/recovery_check.cpp"
REASONS={4:"遥测异常",5:"反馈过期",7:"控制周期间断",19:"承重轴无进展",23:"失去保持",25:"关节反馈中断"}
INJECT=["","J4 反馈过期","总线错误计数增加","控制周期延迟","承重轴反馈冻结","J1 丢失反馈","保持阶段到位标志丢失"]

def read(f):return json.loads(f.read_text("utf8"))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def main():
    proofs=[SOURCE,LAB/"return_planner.cpp",LAB/"return_planner.hpp",ARCH/"startup/rest_start.h",FW/"rest_hold.h"]
    evidence=[ARCH/"pose/measurement_20261231_010417_318688.json",ARCH/"startup/last_read.json",ASSETS/"bench_reference.json"]
    snapshot=read(evidence[-1])
    groups=[[r["q"] for r in read(p)["rows"]] for p in evidence[:2]]+[[snapshot["q"]]]
    assert [len(g) for g in groups]==[100,40,1]
    recorded=read(LAB/"virtual_feedback.json")
    assert recorded["offline_only"] and sha(LAB/"virtual_feedback.json")==read(ASSETS/"return_case.json")["sha256"]
    samples=[q for group in groups for q in group]
    work=["141 369"]
    for q in samples:work.append(" ".join(map(str,q)))
    for row in recorded["ticks"]:
        work.append(" ".join(map(str,[row["us"],row["phase"],int(row["all_drive_flags"]),row["confirmed"],
                                        *row["simulated_input_deg"],*row["virtual_ref_deg"]])))
    WORK.mkdir(exist_ok=True,parents=True)
    env=dict(os.environ,TMP=str(WORK),TEMP=str(WORK))
    exe=WORK/("verify.exe" if os.name=="nt" else "verify")
    args=[shutil.which("g++"),"-O2","-std=c++14",str(SOURCE),str(LAB/"return_planner.cpp"),
          "-I"+str(LAB),"-I"+str(ARCH/"startup"),"-I"+str(FW),"-o",str(exe)]
    if os.name=="nt":args.insert(1,"-static")
    subprocess.run(args,check=True,cwd=WORK,env=env,timeout=60)
    p=subprocess.run([str(exe)],input=("\n".join(work)+"\n").encode("ascii"),stdout=subprocess.PIPE,cwd=WORK,check=True,timeout=20)
    output=p.stdout.decode("ascii").splitlines()
    print("\n".join(output))
    assert output[0]=="archive 141" and output[1].split()[:2]==["verified","369"]
    cases=[]
    for line in output[2:]:
        k,reason,micro,n=map(int,line.split()[1:])
        cases.append(dict(title=INJECT[k],reason=REASONS[reason],reason_id=reason,t=micro/1e6,valid=n,latched=True))
    assert len(cases)==6
    axis=[]
    for i in range(6):
        lo,hi=START_LIMITS[i]
        values=[q[i] for q in samples]
        axis.append(dict(axis=i+1,lo=lo,hi=hi,min=min(values),max=max(values),latest=values[-1],
            denied=sum(not lo<=x<=hi for x in values),outside_model=sum(i+1 in actual_pose(q)["limit_axes"] for q in samples)))
    result=dict(kind="offline_recovery_gate",controller_only=True,execution_allowed=False,
        checked=len(samples),refused=len(samples),groups=list(map(len,groups)),at=snapshot["at"],
        traces=369,peak_error_deg=float(output[1].split()[-1]),axis=axis,cases=cases,
        sha256={f.name:sha(f) for f in [*proofs,*evidence]})
    (ASSETS/"gate.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf8")
if __name__=="__main__":main()
