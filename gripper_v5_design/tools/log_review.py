"""Read the GV5 CSV recorded by ref/host.py without USB, web access or plot dependencies."""
from pathlib import Path
import json,csv,argparse,statistics,math
def summary(path):
 with Path(path).open(encoding='utf-8-sig',newline='') as f:
  rows=list(csv.DictReader(f))
 if len(rows)<2:raise ValueError('需要至少两条有效采样记录')
 for k in ('host_ns','seq','ticket','age_ms','flags','mt_ticks','mean_ma','gap_mm','servo_mv','pwm_us','peak_abs_ma','current_adc','raw6_mv','imon_ma','fault','state'):
  if k not in rows[0]:raise ValueError('缺少 '+k)
 previous=None;lost=0;duplicates=0;pauses=0;stale=0;invalid=0;pos=[];curr=[];mt=[];peaks=[];v=[];f=[];deltas=[]
 for i,r in enumerate(rows):
  ms=int(r['host_ns'])/1e6;seq=int(r['seq']);flags=int(r['flags'])
  if previous:
   dt=ms-previous[0];n=(seq-previous[1])%256
   if dt<=0:raise ValueError('电脑单调时间没有递增')
   deltas.append(dt)
   if dt>2500:pauses+=1
   elif not n:duplicates+=1
   elif n>=128:pauses+=1
   else:lost+=n-1
  previous=(ms,seq)
  if int(r['age_ms']) not in range(52) or not int(r['ticket']):stale+=1;continue
  if r['fault']!='none':f.append(r['fault'])
  if flags&1 and r['mt_ticks']!='':
   tick=int(r['mt_ticks'])
   if not 0<=tick<16384:raise ValueError('编码器角度码不合法')
   mt.append(tick)
  else:invalid+=1
  if flags&5==5 and r['gap_mm']!='':
   x=float(r['gap_mm'])
   if not 0<=x<=66:raise ValueError('开度越界')
   pos.append(x)
  if flags&2 and r['mean_ma']!='' and r['peak_abs_ma']!='':
   ma=int(r['mean_ma']);peak=int(r['peak_abs_ma'])
   if abs(ma)>peak+1:raise ValueError('平均值大于绝对峰值')
   curr.append(ma);peaks.append(peak);v.append(int(r['servo_mv']))
 def measure(a):
  return dict(n=len(a),min=min(a),max=max(a),avg=round(statistics.mean(a),3)) if a else None
 return dict(rows=len(rows),duration_ms=round(sum(deltas),2),interval_ms=measure(deltas),missed_at_least=lost,
             duplicate_seq=duplicates,large_gap_or_restart=pauses,stale=stale,encoder_bad=invalid,
             faults=sorted(set(f)),fault_rows=len(f),ticks=measure(mt),calibrated_gap_mm=measure(pos),
             signed_mA=measure(curr),peak_abs_mA=max(peaks) if peaks else None,vs_before_shunt_mV=measure(v),
             scope='Capture health only. Timing, position error, current accuracy and force require independent references.')
if __name__=='__main__':
 p=argparse.ArgumentParser(description='离线读取采样 CSV，仅分析记录完整性。')
 p.add_argument('csv',type=Path);arg=p.parse_args()
 print(json.dumps(summary(arg.csv),ensure_ascii=False,indent=2))
