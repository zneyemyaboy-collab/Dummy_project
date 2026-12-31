"""Generate a measured-only draft from two directions and independent current references.
No outputs are executable. A draft always requires review before the drive build can accept it.
"""
from pathlib import Path
import csv,sys,statistics,json,argparse,math
base=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(base/'firmware'))
import build
def require(cond,msg):
 if not cond:raise ValueError(msg)
def read(path):
 with open(path,encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def generate(dest):
 dest.mkdir(exist_ok=True,parents=True)
 if (dest/'servo-fit.csv').exists() or (dest/'current-fit.csv').exists():raise FileExistsError('目标文件已存在，拒绝覆盖')
 with (dest/'servo-fit.csv').open('x',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(['station','direction','repeat','opening_mm','encoder_ticks','pulse_us'])
  for q in ('opening','closing'):
   for j in (1,2,3):
    for i in (range(7) if q=='opening' else range(6,-1,-1)):w.writerow([i,q,j,'','',''])
 with (dest/'current-fit.csv').open('x',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(['point','repeat','reference_mA','adc_average','vdda_mV'])
  for i in range(5):
   for j in (1,2,3):w.writerow([i,j,'','',''])
def fit(servo,current,unit,limit,hyst=.8,err=45):
 require(bool(unit.strip()),'请填实物编号')
 require(type(limit)==int and 100<=limit<=1800 and limit%10==0,'检查空台保护电流，单位 mA，须为 10 的整数倍')
 require(len(servo)==42 and len(current)==15,'开度需双向 7 点各 3 次，电流需 5 点各 3 次')
 knots=[];hysteresis=[]
 for i in range(7):
  groups=[]
  for q in ('opening','closing'):
   group=[r for r in servo if int(r['station'])==i and r['direction']==q]
   require(sorted(int(r['repeat']) for r in group)==[1,2,3],'开度记录有缺漏或重复')
   groups.append([[float(r['opening_mm']),int(r['encoder_ticks']),int(r['pulse_us'])] for r in group])
  both=groups[0]+groups[1]
  require(all(0<=u<=66 and 256<=a<=16127 and 500<=p<=2500 for u,a,p in both),'检查测量范围，磁零点不得穿过行程')
  span=lambda j:max(r[j] for r in both)-min(r[j] for r in both)
  require(span(2)<=2,'同一测点应使用同一脉宽比较双向差')
  require(span(0)<=hyst,'开度双向极差超过所设限值，先排除间隙和结构弹性')
  require(span(1)<=100,'编码器重复性差')
  hysteresis.append(round(span(0),3))
  knots.append([round(statistics.median(v[j] for v in both)*(100 if not j else 1)) for j in range(3)])
 require(0<=knots[0][0]<=600 and 6000<=knots[-1][0]<=6600,'开度范围或记录方向不符')
 sign=1 if knots[-1][1]>knots[0][1] else -1
 pulse_sign=1 if knots[-1][2]>knots[0][2] else -1
 require(3800<=abs(knots[-1][1]-knots[0][1])<=5750,'磁角度行程不符')
 for a,b in zip(knots,knots[1:]):
  dg=b[0]-a[0];da=sign*(b[1]-a[1]);dp=pulse_sign*(b[2]-a[2])
  require(250<=dg<=1600 and 130<=da<=1780 and 48*dg<=100*da<=129*dg and 25<=dp<=650,'站点顺序、方向或斜率异常')
 readings=[]
 for i in range(5):
  group=[r for r in current if int(r['point'])==i]
  require(sorted(int(r['repeat']) for r in group)==[1,2,3],'电流记录有缺漏或重复')
  for r in group:
   amp=float(r['reference_mA']);adc=float(r['adc_average']);v=float(r['vdda_mV'])
   require(0<=amp<=1800 and 1300<adc<3700 and 3100<=v<=3500,'测流参考值或 ADC 越界')
   if i==0:require(amp<=1,'第一个电流点为无负载零点')
   readings.append((amp/1000,adc,v))
 zero=round(statistics.median(u[1] for u in readings[:3]))
 require(max(x for x,_,_ in readings)>=.7 and len({round(x,1) for x,_,_ in readings})>=4,'参考点跨度不足')
 slope=round(sum(x*(y-zero) for x,y,v in readings)/sum(x*x for x,y,v in readings))
 require(550<=slope<=710 and 1800<=zero<=2300,'增益或零点偏离硬件预期')
 vdda=round(statistics.median(v for _,_,v in readings))
 residuals=[round(abs((y-zero)*1000/slope-x*1000),2) for x,y,v in readings]
 require(max(v for _,_,v in readings)-min(v for _,_,v in readings)<=50,'逻辑参考电压变化过大，先排除供电波动')
 require(max(residuals)<=err,'电流参考点偏差超过限值')
 return {'unit_id':unit,'origin':'BENCH_MEASURED','accepted':False,'knots':knots,
         'zero_count':zero,'vdda_mV':vdda,'counts_per_A':slope,'limit_mA':limit,
         'span_mm':hysteresis,'fit_max_residual_mA':max(residuals),
         'notice':'人工复核负载、额外验证点、硬限位余量、失联和温升后方可核准。拟合误差不等于全量程精度。'}
def main():
 pa=argparse.ArgumentParser(description='用实测表格拟合标定草稿，不连设备。')
 pa.add_argument('--make-blank',type=Path)
 pa.add_argument('--folder',type=Path);pa.add_argument('--unit');pa.add_argument('--limit-ma',type=int)
 args=pa.parse_args()
 if args.make_blank:generate(args.make_blank);return
 if not (args.folder and args.unit and args.limit_ma):pa.print_help();return
 d=args.folder
 v=fit(read(d/'servo-fit.csv'),read(d/'current-fit.csv'),args.unit,args.limit_ma)
 with (d/'draft.json').open('x',encoding='utf8') as f:json.dump(v,f,indent=2,ensure_ascii=False)
 print('已生成草稿。当前仍禁止动力输出。')
if __name__=='__main__':main()
