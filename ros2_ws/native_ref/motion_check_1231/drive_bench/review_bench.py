"""Review files placed in a local bench directory. No hardware access, no background task."""
from __future__ import annotations
from pathlib import Path
import csv
import json
import argparse
import math
from datetime import datetime
import re
import os
import record_check as bus

HERE=Path(__file__).resolve().parent
TEMPLATE={
    'kind':'unverified','axes':[1,2,3,4,5,6],
    'same_clock':False,'time_alignment_evidence':'',
    'drive_image_sha256':{},'fixture_record':'','independent_sensor_record':'',
    'notes':'仅填已有记录的标识。来源、时基和责任人须另行核验。'
}
def templates(target):
    target.mkdir(exist_ok=True,parents=True)
    for n,fields in [('capture',bus.BUS_COLS),('sensor',bus.OBS_COLS)]:
        p=target/(n+'.template.csv')
        if not p.exists():
            with p.open('x',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerow(fields)
    meta=target/'session.template.json'
    if not meta.exists():
        with meta.open('x',encoding='utf8') as f:json.dump(TEMPLATE,f,indent=2,ensure_ascii=False)

def verify_metadata(data):
    bus.need(isinstance(data,dict),'记录清单格式错误')
    bus.need(set(data)<=set(TEMPLATE),'记录清单包含未知字段')
    fields={**TEMPLATE,**data}
    for name in ['fixture_record','independent_sensor_record','time_alignment_evidence','notes']:
        bus.need(isinstance(fields[name],str) and len(fields[name])<=1024,'记录标识无效')
    bus.need(type(fields['same_clock']) is bool,'同一时基需填写布尔值')
    bus.need(isinstance(fields['axes'],list) and all(type(x)is int and 1<=x<=6 for x in fields['axes'])
             and fields['axes'] and len(set(fields['axes']))==len(fields['axes']),'关节清单错误')
    h=fields['drive_image_sha256']
    bus.need(isinstance(h,dict) and all(key in [str(x) for x in fields['axes']] and
        type(value)is str and re.fullmatch('[a-fA-F0-9]{64}',value) for key,value in h.items()),'板上读回文件校验值格式错误')
    bus.need(fields['kind'] in ('unverified','synthetic','field_record'),'记录来源类型错误')
    bus.need(not fields['same_clock'] or fields['time_alignment_evidence'].strip(),'缺测量时钟对齐记录标识')
    return fields

def review(folder):
    folder=Path(folder)
    inputs=[folder/name for name in ('capture.csv','capture.log') if (folder/name).is_file()]
    bus.need(len(inputs)==1,'每次只分析一份 capture.csv 或 capture.log')
    sensor=folder/'sensor.csv'
    session=folder/'session.json'
    metadata={}
    if session.is_file():
        bus.need(0<session.stat().st_size<131072,'记录清单过大或为空')
        metadata=json.loads(session.read_text('utf-8-sig'))
    info=verify_metadata(metadata)
    r=bus.analyze(inputs[0],sensor if sensor.is_file() else None,info['same_clock'],info['axes'],info['kind'])
    notes=[]
    if info['kind']!='field_record':notes.append('未提供标明现场来源的记录')
    if not info['fixture_record'].strip():notes.append('工装、承载和独立停止回路的核验记录缺失')
    if not info['independent_sensor_record'].strip():notes.append('没有独立测量仪器校验记录')
    if not info['same_clock']:notes.append('总线和传感器的共同时间原点未确认')
    missing=[j for j in info['axes'] if str(j) not in info['drive_image_sha256']]
    if missing:notes.append('缺少板上读回镜像校验值的轴为 '+', '.join('J'+str(i) for i in missing))
    # A hash string in a sidecar is a declaration only. Cross-check actual
    # supplied bytes, but never trust provenance based on a filename.
    files={}
    for axis,sha in info['drive_image_sha256'].items():
        binary=folder/f'J{axis}.readback.bin'
        if not binary.is_file():
            notes.append('J'+axis+' 仅有镜像校验值，没有可比对的只读文件')
            continue
        size=binary.stat().st_size
        bus.need(size==131072, 'J'+axis+' F103CB 的完整读回文件应为 128 KiB')
        files[axis]=bus.digest(binary)
        bus.need(files[axis].lower()==sha.lower(),'J'+axis+' 驱动读回文件与声明的校验值不一致')
    flags=[i for i,row in r['axes'].items() if row['errors']]
    r.update(metadata_notes=notes,metadata_source=bus.digest(session) if session.is_file() else None,
             compared_readback_hashes=files,flagged_axes=flags,hardware_release=False,
             verdict='存在缺项或异常' if flags or notes or r['issues'] else '待人工核验原始证据和机械安全条件')
    return r

def pretty(r):
    lines=['# 独立台架记录分析','',f"共 {r['packets']} 帧，记录跨度 {r['duration_us']/1e6:.6f} 秒。{r['verdict']}。",
           '','仅分析文件，没有设备控制权限。数值未记录时显示为未知。','',
           '| 轴 | 首条位置帧延迟 ms | 位置帧数 | 可识别回包 | 停止后位置帧 | 记录中的最大角速度 °/s |',
           '|---|---:|---:|---:|---:|---:|']
    for k,v in r['axes'].items():
        ms=v['first_delay_us']
        vel=(v['measurement'] or {}).get('peak_interval_speed_deg_s')
        lines.append(f"| J{k} | {ms/1000 if ms is not None else '未知'} | {v['ref_frames']} | {v['feedback']} | {v['after_stop']} | {round(vel,3) if vel is not None else '未知'} |")
    lines.extend(['','角速度是独立测量相邻样本的区间平均值的最大绝对值，不能代替瞬时峰值。',''])
    for note in r['metadata_notes']+r['issues']:lines.append('- '+note)
    for k,v in r['axes'].items():
        if v['errors']:lines.append('- J'+k+'　'+'、'.join(v['errors']))
        obs=v['measurement']
        if not obs:continue
        for e in obs['stop_intervals']:
            delay=e['recorded_isolation_delay_us']
            msg=f"{delay/1000:g} ms" if delay is not None else '未知'
            lines.append(f"- J{k}　记录的隔离信号延迟 {msg}，急停后观测时长 {e['observed_after_stop_us']/1000:g} ms，最大角度变化 {e['largest_observed_angle_change_deg']:.5f}°。")
    return '\n'.join(lines)+'\n'

def archive(folder,dest):
    data=review(folder)
    folder=dest/('review_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    folder.mkdir(exist_ok=False,parents=True)
    (folder/'结果.json').write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
    (folder/'结果.md').write_text(pretty(data),encoding='utf8')
    return data,folder

def main():
    parser=argparse.ArgumentParser(description='仅处理已有文件，不连接 USB、CAN 或串口。')
    parser.add_argument('folder',nargs='?',type=Path,default=HERE/'inbox')
    args=parser.parse_args()
    folder=args.folder
    if not any((folder/n).exists() for n in ('capture.csv','capture.log')):
        print('没有台架记录可读取。文件格式见',HERE/'inbox/README.md')
        return
    try:data,dest=archive(folder,HERE/'reviews')
    except (ValueError,OSError,csv.Error) as exc:parser.error(str(exc))
    print(pretty(data));print('报告已保存到',dest)
if __name__=='__main__':main()
