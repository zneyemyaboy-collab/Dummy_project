"""从原工作区只读提取流式控制器和轨迹校验。将硬件访问代码从独立副本排除。"""
from pathlib import Path
import ast,hashlib,json,sys
BASE=Path(__file__).resolve().parents[1]
TOP=BASE.parent
HERE=BASE/"dummy_studio/refsim"
FW=TOP/"K230_Dummy_USB/firmware/dummy-ref-core-fw/Robot/instances"
ROS=TOP/"ros2_ws"
DRIVER=ROS/"src/dummy_driver/dummy_driver"
BENCH=ROS/"native_ref"
sys.path.insert(0,str(BASE))
from dummy_studio.refsim.compile_model import build,digest

def read(p):return p.read_text(encoding="utf-8")
def dump(p,d):p.write_text(json.dumps(d,ensure_ascii=False,indent=2)+"\n",encoding="utf8",newline="\n")
def write(p,s):p.write_text(s,encoding="utf-8",newline="\n")

def extract():
    source={}
    files={}
    for task in (FW/"stream_controller.cpp",FW/"stream_controller.h",BENCH/"model.cpp",
                 DRIVER/"checks.py",DRIVER/"ref_motion.py",DRIVER/"ref_native.py",
                 TOP/"K230_Dummy_USB/build/can_idle_fix_20261228/offline_descriptor.json"):
        target=HERE/task.name
        source[task.relative_to(TOP).as_posix()]=digest(task)
        if task.name=="ref_native.py":
            text=read(task)
            # 只复制格式校验、编码解码、内存闭环使用的设备方法。原串口和 USB 入口完全不打包。
            text=text[:text.index("class EnableGate:")]+text[text.index("@dataclass\nclass Device:"):]
            text=text[:text.index("    def _check_disabled_idle")]+text[text.index("    def counters("):]
            text=text[:text.index("        if type(self.standby)")]+(
                '        if self.standby or self.transition is not None:\n'
                '            raise RefError("模拟设备没有电源和物理使能端点")\n'
            )+text[text.index("        self._seq = 0"):]
            text=text[:text.index("        if self._gate and")]+(
                "        validate_request(ep,payload,size,self.writable)\n"
            )+text[text.index("        # Keep marker"):]
            text='"""仅用于内存传输的 REF 端点格式校验和设备会话。"""\n'+text[text.index("from dataclasses import"):]
            assert not any(token in text for token in ("import usb","usb_device","set_standby","EnableGate","StandbyGate","_gate"))
            ast.parse(text)
            write(target,text)
        elif task.suffix==".json":
            target.write_bytes(task.read_bytes())
        else:
            write(target,read(task))
        files[task.name]=digest(target)
    native=json.loads(read(BENCH/"native_motion.json"))
    assert native['names']==[f"j{i+1}" for i in range(6)]
    dump(HERE/"moveit_fixture.json",native)
    files["moveit_fixture.json"]=digest(HERE/"moveit_fixture.json")
    source["ros2_ws/native_ref/native_motion.json"]=digest(BENCH/"native_motion.json")
    dump(HERE/"manifest.json",dict(hardware=False,source=source,files=files))
    src=BENCH/"motion_check_1231/ref_return_lab/virtual_feedback.json"
    replay=json.loads(read(src))
    assert replay["offline_only"] is True
    ticks=[[s["us"]/1e6,*[round(q,6) for q in s["virtual_ref_deg"]],*[round(q,6) for q in s["simulated_input_deg"]],s["phase"],s["confirmed"]] for s in replay["ticks"]]
    assert len(ticks)==369 and ticks[-1][-1]==1
    dump(BASE/"dummy_studio/assets/return_case.json",dict(source="ref_return_lab",simulated=True,rows=ticks,sha256=digest(src)))
    archived=json.loads(read(BASE/"review/dual_readback.json"))["after"]
    dump(BASE/"dummy_studio/assets/bench_reference.json",{k:archived[k] for k in ("q","at","power","enabled","state","fault")})

if __name__=="__main__":
    extract()
    build()
