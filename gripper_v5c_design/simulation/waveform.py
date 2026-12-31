from pathlib import Path
import base64,json,gzip,csv
from make_models import ROOT,RESULTS
def rows(file):return list(csv.DictReader((RESULTS/file).open(encoding='utf-8-sig')))
def build():
    meta=json.loads((RESULTS/'cases.json').read_text('utf8'))
    metrics={d['case']:d for f in ('phase.csv','buck.csv','link.csv')for d in rows(f)}
    title={'step_12':'12 V 负载阶跃','step_18':'18 V 负载阶跃','step_24':'24 V 负载阶跃','step_18_fine':'18 V 阶跃 · 步长减半',
      'dedicated_pair':'24 V 同源独立动力线','axis_unload':'24 V 轴负载突然减小','shared_heavy':'24 V 共享线束重负载','upper_tolerance':'24 V 上浮 5% 的压力测试',
      'warm_contacts':'12 V 线路电阻加大','nominal_hold':'24 V 模拟夹持负载','short_pulse':'24 V 回灌 0.5 A × 0.1 ms',
      'regen_small':'24 V 回灌 0.5 A × 0.6 ms','regen_fine':'24 V 回灌 · 步长减半','regen_stress':'24 V 回灌 1 A × 1 ms',
      'regen_Cminus20':'24 V 回灌 · 输入电容减少 20%','regen_lower_bus':'18 V 回灌 0.5 A × 0.6 ms','cold_24_fine':'24 V 冷启动 · 步长减半',
      'phase_18_fine':'17.3 V 正向 · 步长减半','phase_lowL':'绕组电感 3.2 mH','phase_highL':'绕组电感 4.8 mH',
      'phase_16k':'16 kHz 调制','phase_40k':'40 kHz 调制','phase_hot':'固定占空比 · 热态电阻','phase_fixedD_lowR':'固定占空比 · 绕组电阻降低 20%',
      'phase_hold':'0.2 A 保持电流','rail_step':'250 至 450 mA · 总电容 67.6 µF','rail_step_C_half':'250 至 450 mA · 33.8 µF',
      'rail_step_local':'250 至 450 mA · 45.5 µF','rail_step_derated':'250 至 450 mA · 22.75 µF','rail_L80':'电感减小 20%','buck_18_fine':'17.3 V 输入 · 步长减半'}
    for r in meta:
        k=r['id'];v=r['model_vars'];mv=metrics[k];m=r['model']
        if k not in title:
            if k.startswith('cold_'):title[k]=f"{v['Vs']} V 冷启动 · 理想电压阶跃"
            if k.startswith('duty_'):title[k]=f"固定占空比 {int(v['D']*100)}%"
            if k.startswith(('phase_','reverse_')):title[k]=f"VM {v['Vs']} V · "+('正向'if v['Pos']else '反向')+' 0.6 A'
            if k.startswith('buck_'):title[k]=f"VM {v['Vs']} V · {v['Ibase']*1000:g} mA"
        r['name']=title[k]
        r['wave']=base64.b64encode(gzip.compress((RESULTS/r['file']).read_bytes(),compresslevel=5,mtime=0)).decode('ascii')
        if m=='J6_Bus':
            note=f"六轴等效负载 {v['Iarm0']:g} 至 {v['Iarm1']:g} A，夹爪 VM 侧等效负载 {v['Iload0']:g} 至 {v['Iload1']:g} A。"
            if v['Iload1']<0:note+='负号表示人为注入板内 VM 的回灌电流。二极管 D1 阻止反向释放，板内峰值可高于插头电压。测试幅值未经实机测定。'
            elif k.startswith('cold_'):note='从完全放电状态向电容施加理想阶跃。未建模实际电源的软启动、限流和保险丝熔断，尖峰展示敏感性，不能用它选保险。禁止实机热插拔。'
            elif k=='dedicated_pair':note+='电流图里的总电流仍包含夹爪，但原臂线束首段现在只经过六轴电流。'
            else:note+='源端和夹爪共用路径的压降随电流上升。原设计双线最大 3 A，实际线束和端子尚未测量。'
        elif m=='Phase_A':
            r['metric']=float(mv['phase_pp_mA'])
            note=f"参考绕组 {v['Rcoil']:g} Ω、{1000*v['Lcoil']:g} mH，调制 {v['F']/1000:g} kHz。固定占空比测试，R9 只测特定桥臂的低侧电流，读数有方向和采样窗口。原厂闭环与实际电机待测。"
        else:
            r['metric']=float(mv['Vpp_mV'])
            note=f"主电感 {v['L1']*1e6:g} µH，输出等效电容 {v['Cap']*1e6:g} µF，开关频率 {v['F']/1e6:g} MHz。固定占空比连续导通工况，未复现芯片内部反馈补偿。阶跃前 20 个完整周期用于稳态纹波。"
        r['note']=note
    assert len(meta)==52 and len(set(r['name']for r in meta))==len(meta)
    h=(ROOT/'waveform.in.html').read_text('utf8').replace('@PAYLOAD@',json.dumps(meta,ensure_ascii=False,separators=(',',':')))
    p=ROOT/'28D-交互波形.html';p.write_text(h,'utf8');print(len(meta),p.name,p.stat().st_size)
if __name__=='__main__':build()
