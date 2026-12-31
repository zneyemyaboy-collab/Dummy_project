"""Build only. No USB device, programmer or target is opened."""
from pathlib import Path
import os,subprocess,shutil,argparse,csv,hashlib,math,json
ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'
OUT=ROOT/'output/firmware'
WORK=ROOT/'work/f103'
ARM=Path(os.environ.get('ARM_GCC_BIN',str(Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin')))
LIB=next(ROOT.parent.glob('1.Dummy*/*/2.Firmware/dummy-35motor-fw'))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(*cmd):
 subprocess.run([str(x) for x in cmd],cwd=WORK,check=True)
def tool(name):
 p=ARM/('arm-none-eabi-'+name+'.exe')
 if p.exists():return str(p)
 return shutil.which('arm-none-eabi-'+name) or str(p)
def build(k,calfile=None):
 WORK.mkdir(parents=True,exist_ok=True);OUT.mkdir(parents=True,exist_ok=True)
 variant=k+('-measured' if calfile else '-off')
 target='S62-F103-'+variant
 cpp=FW/'target/main.cpp'
 profile=WORK/'board_profile.hpp'
 tag='Type::Step15' if k=='B' else 'Type::Servo9'
 params='{'+tag+'}'
 drive='false'
 if calfile:
  q=json.loads(Path(calfile).read_text('utf-8-sig'))
  if (q.get('origin')!='BENCH_MEASURED' or not q.get('unit') or not all(q.get(i)is True for i in ['accepted','power_off_start_checked','wire_order_checked','current_tested','calibrated_no_wrap','travel_limits_checked'])):raise ValueError('hardware-specific bench approval required')
  if q.get('version')!=k:raise ValueError('wrong hardware')
  rows=q['knots']
  seq=[q[i] for i in ('vdda_mV','zero_count','counts_per_A','max_mA','servo_current_mA')]
  if not all(type(i)is int for i in seq) or len(rows)!=7 or any(len(r)!=2 or any(type(t)is not int for t in r)for r in rows):raise ValueError('bad calibration')
  if not (3160<=seq[0]<=3430 and 1790<=seq[1]<=2280 and 1100<=seq[2]<=1370 and 100<=seq[3]<=650 and 40<=seq[4]<=220):raise ValueError('ADC range')
  if not (0<=rows[0][0]<=600 and 6000<=rows[-1][0]<=6600):raise ValueError('stroke')
  direction=1 if rows[-1][1]>rows[0][1] else -1
  for i,(g,raw) in enumerate(rows):
   if not 64<=raw<=(16319 if k=='B' else 4031):raise ValueError('wrap')
   if i:
    dg=g-rows[i-1][0];d=direction*(raw-rows[i-1][1]);lo,hi=(170,260)if k=='B' else(5,11)
    if not (200<=dg<=1500 and lo*dg<=d*100<=hi*dg):raise ValueError('direction or slope')
  params='{'+tag+',true,'+','.join(map(str,seq))+',{'+','.join('{%d,%d}'%tuple(r) for r in rows)+'}}'
  drive='true'
 profile.write_text('#pragma once\nnamespace profile{using namespace s62;constexpr bool drive='+drive+';constexpr Calibration cfg'+params+';}\n',encoding='ascii')
 cmsis=LIB/'Drivers/CMSIS'
 flags=['-mcpu=cortex-m3','-mthumb','-O2','-g','-ffunction-sections','-fdata-sections','-fno-common','-DSTM32F103xB','-DHSE_VALUE=12000000U']
 flags+=['-I'+str(v) for v in (FW/'shared',WORK,cmsis/'Include',cmsis/'Device/ST/STM32F1xx/Include')]
 startup=LIB/'startup/startup_stm32f103xb.s'; ld=LIB/'STM32F103CBTx_FLASH.ld'
 run(tool('gcc'),*flags,'-c',startup,'-o','start.o')
 run(tool('g++'),*flags,'-std=c++17','-Wall','-Wextra','-Werror','-fno-rtti','-fno-exceptions','-fno-threadsafe-statics','-fstack-usage','-c',cpp,'-o','main.o')
 run(tool('gcc'),*flags,'-nostartfiles','--specs=nano.specs','--specs=nosys.specs','-T'+str(ld),'start.o','main.o','-Wl,--gc-sections,-Map=firmware.map','-Wl,--start-group','-lc','-lm','-lgcc','-Wl,--end-group','-o',target+'.elf')
 elf=WORK/(target+'.elf')
 run(tool('objcopy'),'-O','ihex',elf,target+'.hex')
 run(tool('objcopy'),'-O','binary',elf,target+'.bin')
 run(tool('objcopy'),'-I','ihex','-O','binary',target+'.hex','verify.bin')
 data=(WORK/'verify.bin').read_bytes()
 assert data==(WORK/(target+'.bin')).read_bytes() and len(data)<131072
 assert int.from_bytes(data[:4],'little')==0x20005000
 assert 0x08000000<=int.from_bytes(data[4:8],'little')<0x08000000+len(data) and data[4]&1
 assert not subprocess.check_output([tool('nm'),'-u',str(elf)]).strip()
 published=OUT
 published.mkdir(exist_ok=True)
 for ext in ('hex','elf','bin'):shutil.copyfile(WORK/(target+'.'+ext),published/(target+'.'+ext))
 size=subprocess.check_output([tool('size'),str(elf)],text=True)
 log=dict(profile=variant,actuation_permitted=(drive=="true"),compiler=subprocess.check_output([tool('gcc'),'--version'],text=True).splitlines()[0],
          cmsis=str(cmsis.relative_to(ROOT.parent)),binary_bytes=len(data),size=size.splitlines()[-1].split()[:5],
          sha256={x.name:sha(x) for x in [cpp,*sorted((FW/'shared').glob('*.hpp')),startup,ld,profile,elf,WORK/(target+'.bin'),WORK/(target+'.hex')]},
          passed=['ELF symbols','stack pointer','reset vector','HEX reimport'],not_tested=['board','CAN','actuator','encoder','power'])
 (ROOT/'reports'/('build-'+target+'.json')).write_text(json.dumps(log,indent=2),encoding='utf8')
 print(size,log['passed'])
if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--calibration',type=Path);a.add_argument('--variant',choices=['A','B'])
 x=a.parse_args()
 if x.calibration and not x.variant:raise SystemExit('Select hardware explicitly')
 for k in x.variant or 'AB':build(k,x.calibration)
