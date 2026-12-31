"""只读分析已导出的总线记录。只接受文件，没有发送、串口或在线操作接口。"""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import argparse
from bisect import bisect_left
import csv
import hashlib
import json
import math
import re
import struct

BUS_COLS = ('t_us','bus','id_hex','dlc','data_hex','origin')
OBS_COLS = ('t_us','axis','angle_deg','estop','power_isolated','load_n')
GEAR = (50,50,50,50,50,1)
SIGN = (1,-1,1,-1,-1,1)
REST = (0.,-75.,180.,0.,0.,0.)
LIMITS = ((-170,170),(-75,90),(35,180),(-180,180),(-120,120),(-720,720))
START = ((-.1,.1),(-78.2,-74.95),(179.95,183.1),(-.15,.15),(-.15,.15),(-.5,.5))
CEILING = (1.,3.6,3.6,1.,1.,1.)
LIMIT_US = 25_000
MAX_BYTES=64*1024*1024
MAX_ROWS=500_000
DUMP=re.compile(r'^\((\d{1,13})\.(\d{1,6})\)\s+([A-Za-z0-9_.:-]{1,40})\s+([A-Fa-f0-9]{3})#([A-Fa-f0-9]{0,16})$')
def need(ok,reason):
    if not ok: raise ValueError(reason)

def integer(t):
    need(re.fullmatch('[0-9]{1,19}',t) is not None,'时间或长度必须是非负整数')
    return int(t)

def finite(t):
    f=float(t)
    need(math.isfinite(f),'出现非有限测量值')
    return f

def digest(file):
    need(file.is_file() and 0<file.stat().st_size<=MAX_BYTES,'文件为空、不存在或超过 64 MiB')
    return hashlib.sha256(file.read_bytes()).hexdigest()

@dataclass(frozen=True)
class Packet:
    us:int
    bus:str
    identifier:int
    data:bytes
    origin:str

def packet(us, bus, address, dlc, payload, origin):
    need(re.fullmatch('[0-9a-fA-F]{1,3}',address) and int(address,16)<=2047,'仅支持标准 11 位 CAN 数据帧')
    need(re.fullmatch('[0-9a-fA-F]*',payload) and len(payload)==2*dlc and 0<=dlc<=8,'DLC 或数据长度错误')
    need(origin in ('ref','drive','unknown'),'来源须为 ref、drive 或 unknown')
    need(re.fullmatch(r'[A-Za-z0-9_.:-]{1,40}',bus),'总线名格式错误')
    return Packet(us,bus,int(address,16),bytes.fromhex(payload),origin)

def parse_bus(file):
    digest(file)
    channel=None
    last=-1
    count=0
    with file.open('r',encoding='utf-8-sig',newline='') as f:
        is_csv=file.suffix.lower()=='.csv'
        rows=csv.reader(f,strict=True) if is_csv else f
        if is_csv: need(tuple(next(rows,()))==BUS_COLS,'CAN CSV 表头不符')
        for line,row in enumerate(rows,2 if is_csv else 1):
            try:
                if is_csv:
                    need(len(row)==6,'字段数不符')
                    p=packet(integer(row[0]),row[1],row[2],integer(row[3]),row[4],row[5])
                else:
                    if not row.strip(): continue
                    m=DUMP.fullmatch(row.strip())
                    need(m is not None,'需要标准 candump 时间戳与数据帧')
                    p=packet(int(m[1])*1_000_000+int(m[2].ljust(6,'0')),m[3],m[4],len(m[5])//2,m[5],'unknown')
                need(p.us>=last,'时间戳倒退')
                if channel is None:channel=p.bus
                need(p.bus==channel,'一份记录只能包含一条已对时总线')
                count+=1
                need(count<=MAX_ROWS,'记录过长')
            except ValueError as e:raise ValueError(f'总线记录第 {line} 行。{e}') from None
            last=p.us
            yield p
    need(count>0,'未记录到帧')

def sensors(file):
    if file is None:return {}
    digest(file)
    axes={}
    with file.open('r',encoding='utf-8-sig',newline='') as f:
        rr=csv.reader(f,strict=True)
        need(tuple(next(rr,()))==OBS_COLS,'独立测量 CSV 表头不符')
        for i,row in enumerate(rr,2):
            need(i<=MAX_ROWS+1 and len(row)==6,f'测量第 {i} 行格式错误')
            t=integer(row[0]); axis=integer(row[1])
            need(1<=axis<=6 and all(v in ('0','1') for v in row[3:5]),f'测量第 {i} 行信号无效')
            a=finite(row[2])
            need(abs(a)<=1440,'测量角度量纲或圈数异常')
            group=axes.setdefault(axis,[])
            need(not group or t>group[-1][0],'单轴时间必须递增')
            need(not group or abs(a-group[-1][1])<180,'角度跳变或圈数未知')
            group.append((t,a,int(row[3]),int(row[4]),finite(row[5]) if row[5] else None))
    need(axes,'独立测量无记录')
    return axes

def angle(index,turns):
    return REST[index]+SIGN[index]*turns*360/GEAR[index]

def sensor_report(rows,enable_time,first_goal,clock_linked):
    if not rows:return None
    pairs=list(zip(rows,rows[1:]))
    gaps=[b[0]-a[0] for a,b in pairs]
    peak=max((abs((b[1]-a[1])*1e6/(b[0]-a[0])) for a,b in pairs),default=None)
    stops=[b[0] for a,b in pairs if a[2]==0 and b[2]==1]
    edges=[b[0] for a,b in pairs if a[3]==0 and b[3]==1]
    loads=[r[4] for r in rows if r[4] is not None]
    out=dict(samples=len(rows),peak_interval_speed_deg_s=peak,max_gap_us=max(gaps,default=None),
             load_min_n=min(loads,default=None),load_max_n=max(loads,default=None),load_samples=len(loads),
             stop_rising_edges=stops,isolation_rising_edges=edges,first_command_difference_deg=None,
             assurance='仅为采样区间统计。未独立核实工装、时钟、传感器或受力。')
    if clock_linked and enable_time is not None and first_goal is not None:
        prior=next((r for r in reversed(rows) if r[0]<=enable_time),None)
        later=next((r for r in rows if r[0]>=enable_time),None)
        if prior and later and enable_time-prior[0]<LIMIT_US and later[0]-enable_time<LIMIT_US:
            out['first_command_difference_deg']=round(first_goal-prior[1],7)
            out['angle_at_or_before_enable_deg']=prior[1]
            out['measurement_age_us']=enable_time-prior[0]
    # No interpolation, no invented 'stopped' flag, no hardware pass.
    out['stop_intervals']=[]
    times=[r[0] for r in rows]
    for idx,edge in enumerate(stops):
        end=stops[idx+1] if idx+1<len(stops) else rows[-1][0]+1
        period=rows[bisect_left(times,edge):bisect_left(times,end)]
        n=bisect_left(edges,edge)
        isolated=edges[n] if n<len(edges) and edges[n]<end else None
        out['stop_intervals'].append(dict(stop_us=edge,
            recorded_isolation_delay_us=None if isolated is None else isolated-edge,
            observed_after_stop_us=period[-1][0]-edge,
            largest_observed_angle_change_deg=max(abs(r[1]-period[0][1]) for r in period),
            isolated_at_stop=bool(period[0][3]),still_isolated_at_end=bool(period[-1][3])))
    return out

def analyze(file,measure=None,same_clock=False,expected_axes=(1,2,3,4,5,6),kind='unverified'):
    """Report evidence quality, not permission. No data here allows arming."""
    need(kind in ('unverified','synthetic','field_record'),'记录类型错误')
    need(expected_axes and len(set(expected_axes))==len(expected_axes) and all(n in range(1,7) for n in expected_axes),
         '轴清单须为 1 至 6 的非重复编号')
    need(not same_clock or measure is not None,'共同时钟声明缺少独立测量文件')
    first_hash=digest(file)
    measure_hash=digest(measure) if measure else None
    readings=sensors(measure)
    axes={i:dict(enabled=False,closed=False,begin=None,last=None,first_goal=None,first_time=None,
              first_cap_dps=None,first_delay_us=None,max_cap_dps=None,ref_frames=0,feedback=0,
              first_reply_us=None,flag_with_error=0,ambiguous=0,repeated=0,
              max_ref_gap_us=None,max_reply_gap_us=None,halt=None,after_stop=0,
              stop_state_feedback=0,unknown_sender=0,late_feedback=0,errors=set()) for i in expected_axes}
    start=end=None
    count=unknown=0
    previous_reply={}
    keys={}
    problems=set()
    for p in parse_bus(file):
        if start is None:start=p.us
        end=p.us;count+=1
        aid,cmd=divmod(p.identifier,128)
        if aid not in axes and aid!=0:
            unknown+=1
            if cmd in (1,3,4,5,6,7):problems.add('发现范围外节点的控制帧')
            continue
        if cmd==1:
            need(len(p.data)==8,'开关帧长度不符')
            value=struct.unpack_from('<I',p.data)[0]
            need(value in (0,1),'开关值无效')
            if p.origin=='drive':problems.add('开关帧来源冲突')
            for j in (axes if aid==0 else [aid]):
                a=axes[j]
                if p.origin=='unknown':a['unknown_sender']+=1
                if value==1:
                    if a['closed']:a['errors'].add('停止后出现新的使能请求')
                    if a['enabled']:
                        a['repeated']+=1;a['errors'].add('重复使能')
                    if a['begin'] is not None:a['errors'].add('记录跨多个请求，须分别分析')
                    else:a['begin']=p.us
                    a['enabled']=True
                else:
                    if a['halt'] is None:a['halt']=p.us
                    a['enabled']=False;a['closed']=True
            continue
        if cmd not in (7,0x23):
            if cmd not in (0x25,):problems.add('包含其他控制或未分类帧')
            continue
        if not aid:
            problems.add('无法将广播位置帧归到六轴')
            continue
        a=axes[aid]
        i=aid-1
        if cmd==7:
            need(len(p.data)==8,'位置帧长度不符')
            rev,rps=struct.unpack('<ff',p.data)
            need(math.isfinite(rev) and math.isfinite(rps),'位置帧非有限')
            goal=angle(i,rev)
            vel=rps*360/GEAR[i]
            if p.origin=='unknown':a['unknown_sender']+=1
            if p.origin=='drive':a['errors'].add('位置指令来源冲突')
            if not a['enabled']:a['errors'].add('无对应使能的位置帧')
            if a['closed']:
                a['after_stop']+=1;a['errors'].add('停止后仍有位置帧')
            if not 0<vel<=CEILING[i]+1e-5:a['errors'].add('速度字段超出候选限速或无效')
            if not LIMITS[i][0]<=goal<=LIMITS[i][1]:a['errors'].add('目标超出关节限位')
            if a['first_goal'] is None:
                a['first_time']=p.us
                a['first_goal']=goal;a['first_cap_dps']=vel
                if a['begin'] is not None:a['first_delay_us']=p.us-a['begin']
                if a['first_delay_us'] is None or a['first_delay_us']>=LIMIT_US:a['errors'].add('首帧时效缺失或超限')
                if i in (1,2) and abs(goal-REST[i])>.0001:a['errors'].add('承重轴首帧与指定目标不符')
            if a['last'] is not None:
                delta=p.us-a['last']
                a['max_ref_gap_us']=max(a['max_ref_gap_us'] or 0,delta)
                if delta>=LIMIT_US or delta==0:a['errors'].add('位置帧超时或重号时间')
            a['last']=p.us
            a['max_cap_dps']=max(a['max_cap_dps'] or 0,vel)
            a['ref_frames']+=1
            keys[aid]=goal
        elif p.origin=='drive':
            need(5<=len(p.data)<=8 and p.data[4] in (0,1),'回包格式异常')
            value=struct.unpack_from('<f',p.data)[0]
            need(math.isfinite(value),'回包角度异常')
            if a['closed']:a['stop_state_feedback']+=1
            if not a['enabled'] or a['last'] is None:continue
            if a['first_reply_us'] is None:
                a['first_reply_us']=p.us-a['first_time']
                if a['first_reply_us']>=LIMIT_US:a['errors'].add('反馈首帧超时')
            if aid in previous_reply:
                gap=p.us-previous_reply[aid]
                a['max_reply_gap_us']=max(a['max_reply_gap_us'] or 0,gap)
                if gap>=LIMIT_US or gap==0:a['errors'].add('反馈间隔超限或时间重复')
            previous_reply[aid]=p.us
            if p.us-a['last']>=LIMIT_US:a['late_feedback']+=1
            a['feedback']+=1
            # This flag can refer to the preceding target. It cannot qualify a new goal.
            if p.data[4] and abs(angle(i,value)-keys[aid])>=.1:
                a['flag_with_error']+=1
        elif p.origin=='unknown':
            # Queries and replies share IDs. A USB logger's RX tag is not the node identity.
            a['ambiguous']+=1
    data={}
    for j,a in axes.items():
        if not a['ref_frames']:a['errors'].add('无位置指令证据')
        if not a['feedback']:a['errors'].add('缺可区分来源的位置反馈')
        if a['ambiguous'] or a['unknown_sender']:a['errors'].add('发送来源不明')
        if a['flag_with_error']:a['errors'].add('到位标志与最近目标存在偏差')
        if previous_reply.get(j) is not None and a['last'] is not None and a['last']-previous_reply[j]>=LIMIT_US:
            a['errors'].add('位置反馈在发帧结束前中断')
        if a['late_feedback']:a['errors'].add('反馈与最后目标的间隔超限')
        if a['begin'] is None:a['errors'].add('无可识别的使能时间')
        if a['halt'] is None:a['errors'].add('停止窗口不完整')
        if a['last'] is not None and a['halt'] is not None:
            if (a['halt']-a['last'])>=LIMIT_US:a['errors'].add('停止前位置输出空档')
        sensor=sensor_report(readings.get(j,[]),a['begin'],a['first_goal'],same_clock)
        if not sensor:a['errors'].add('缺外部独立测量')
        else:
            if not same_clock:a['errors'].add('总线与测量时基未确认')
            if sensor['first_command_difference_deg'] is None:a['errors'].add('缺使能时刻附近的独立角度')
            else:
                q=sensor['angle_at_or_before_enable_deg']
                if not START[j-1][0]<=q<=START[j-1][1]:a['errors'].add('起始角度超出原检查范围')
                if j not in (2,3) and abs(sensor['first_command_difference_deg'])>.02:
                    a['errors'].add('非承重轴首帧与使能前实测角度不一致')
            if not sensor['stop_intervals']:a['errors'].add('缺独立急停沿')
            if any(t['recorded_isolation_delay_us'] is None or not t['still_isolated_at_end']
                   for t in sensor['stop_intervals']):a['errors'].add('隔离信号缺失或未保持')
            if sensor['load_samples']!=sensor['samples']:a['errors'].add('负载数据不完整')
            if sensor['max_gap_us'] is None or sensor['max_gap_us']>=LIMIT_US:a['errors'].add('独立采样时间间隔异常')
            if not sensor['stop_intervals'] or any(t['observed_after_stop_us']==0 for t in sensor['stop_intervals']):
                a['errors'].add('无有效的急停后观察窗口')
        a['errors']=sorted(a['errors'])
        data[str(j)]={**a,'measurement':sensor}
    need(digest(file)==first_hash and (not measure or digest(measure)==measure_hash),'分析期间输入文件发生变化')
    return dict(artifact='file_analysis_only',source=kind,operator_declared_clock_match=same_clock,
       bus_sha256=first_hash,obs_sha256=measure_hash,
       duration_us=end-start,packets=count,ignored_other_node_frames=unknown,
       issues=sorted(problems),axes=data,hardware_release=False,
       limits='文件来源和同步关系需独立核验。不能据此判定设备安全或生成使能许可。')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture',type=Path,help='已保存的 CSV 或常规 candump 日志')
    parser.add_argument('--measure',type=Path,help='已有的独立传感器 CSV')
    parser.add_argument('--same-clock',action='store_true',help='两文件时基和时间原点均已经独立确认')
    parser.add_argument('--axes',default='1,2,3,4,5,6')
    parser.add_argument('--out',type=Path)
    args=parser.parse_args()
    try:
        data=analyze(args.capture,args.measure,args.same_clock,tuple(map(int,args.axes.split(','))))
        text=json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)
        if args.out:
            with args.out.open('x',encoding='utf8') as out:out.write(text+'\n')
        else:print(text)
    except (ValueError,OSError,csv.Error) as e:
        parser.error(str(e))

if __name__=='__main__':main()
