"""Run additional user-specified points outside the frozen benchmark. Never opens a robot port."""
import argparse,csv,json,time,math
from pathlib import Path
from datetime import datetime
from reference import np,bus,buck,bridge
from reference import initial_bus,bus_dc,pwm_ref,buck_exact
from make_models import ROOT
from plecs_runner import Bench
def main():
    ap=argparse.ArgumentParser(description="离线复算。仅调用本机 PLECS，不连接机械臂。")
    for opt,label,default in [
        ('supply','受控电源电压 V',24.),('arms','六轴稳定负载 A',2.2),('idle','六轴初始 A',1.4),
        ('shared','共用线路等效总回路阻抗 Ω',.22),('tail','后段等效总回路阻抗 Ω',.18),
        ('load','夹爪 VM 侧负载 A',.42),('phase','绕组参考电流幅值 A',.6),
        ('ohm','实测单相电阻 Ω',5.6),('mh','实测单相电感 mH',4.),
        ('cvm','VM 有效电容 µF',111.9),('lead','输入回路电感 µH',2.),
        ('aux','5 V 连续导通测试负载 A',.25)]:
        ap.add_argument('--'+opt,type=float,default=default,help=label+'，默认 '+str(default))
    a=ap.parse_args()
    if any(not math.isfinite(v)or v<0 for v in vars(a).values())or min(a.supply,a.phase,a.ohm,a.mh,a.cvm,a.lead,a.aux)<=0:
        ap.error('请给有限正值，电流、线路电阻可以为零，绕组测试电流必须为正。')
    v=bus().params|dict(Vs=a.supply,Iarm0=a.idle,Iarm1=a.arms,Rcom=a.shared,Rtail=a.tail,
        Iload1=a.load,Cvm=a.cvm*1e-6,Lline=a.lead*1e-6)
    try:
        v.update(initial_bus(v));vm=float(bus_dc(v,a.arms,a.load)[3])
    except AssertionError:ap.error('所选工作点不满足本模型初始化假设，电压需处在 D1 导通且 TVS 不动作的范围内。')
    phase=bridge().params|dict(Vs=vm,Rcoil=a.ohm,Lcoil=a.mh*.001)
    phase['D']=round((a.ohm+.11)*a.phase/(vm+.05*a.phase),4)
    rail=buck().params|dict(Vs=vm,Ibase=a.aux,Istep=a.aux)
    rail['D']=round((5.15306+.75*a.aux)/vm,4)
    if not 0<phase['D']<.995 or not 0<rail['D']<1:ap.error('电压、负载与本固定占空比基准不相容。')
    y=buck_exact(rail);rail.update(Iinit=y['Iinit'],Vinit=y['Vinit'])
    new=ROOT/'extra'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    new.mkdir(parents=True,exist_ok=False)
    result={'setup':vars(a),'test_only':True,'outputs':{},'disclaimer':'仅仿真，未连接设备。负载来自输入参数，不是电机自动换算值。'}
    with Bench()as bench:
        for m,opts in [(bus(),v),(bridge(),phase),(buck(),rail)]:
            t,b=bench.sim(m,opts)
            np.savetxt(new/(m.name+'.csv'),np.vstack([t,b]).T,delimiter=',',header='time_s,'+','.join(m.channels),comments='',fmt='%.10g')
            result['outputs'][m.name]={'vars':opts,'channels':m.channels,'min':b.min(axis=1).tolist(),'max':b.max(axis=1).tolist(),'last':b[:,-1].tolist()}
    (new/'summary.json').write_text(json.dumps(result,indent=2,ensure_ascii=False),'utf8')
    box=result['outputs']['J6_Bus'];pk=box['max'][0];low=box['min'][2];high=box['max'][2]
    notes=['# 额外工况复算','',f'供电 {a.supply:g} V，轴端等效 {a.arms:g} A，VM 负载 {a.load:g} A。',f'J1 电压 {low:.3f} 至 {high:.3f} V，电源侧峰值 {pk:.3f} A。','']
    if low<12 or high>24:notes+=['J1 超出 12 至 24 V 工作范围。']
    if pk>3:notes+=['总电流超过 3 A 筛查线。若使用独立支路，应按各段实际电流另行核对。']
    if y['Iinit']<=0:notes+=['降压级进入连续导通模型适用范围之外，不能据此估算轻载纹波。']
    notes+=['固定占空比下按导通阻抗估算调制比，绕组和 5 V 输出只作为参数敏感性对照。不能据此允许实机接电。','三个文件的模型变量及通道见 summary.json。']
    (new/'说明.md').write_text('\n'.join(notes)+'\n','utf8')
    print(new);print(*notes[2:4],sep='\n')
if __name__=='__main__':main()
