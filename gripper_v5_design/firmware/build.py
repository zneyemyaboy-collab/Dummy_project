"""Build only. No USB device, programmer or target is opened."""
from pathlib import Path
import os,subprocess,shutil,argparse,csv,hashlib,math,json
ROOT=Path(__file__).resolve().parents[1]
FW=ROOT/'firmware'
OUT=ROOT/'output/firmware'
WORK=ROOT/'work/f103'
ARM=Path(os.environ.get('ARM_GCC_BIN',str(Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin')))
LIB=next(ROOT.parent.glob('1.Dummy*/*/2.Firmware/dummy-35motor-fw'))
def config(path,drive):
 if path is None:
  if drive:raise ValueError('Drive build requires measured data')
  return 'constexpr gv5::Calibration cfg{};'
 x=json.loads(Path(path).read_text(encoding='utf-8-sig'))
 if x.get('origin')!='BENCH_MEASURED' or not x.get('unit_id') or x.get('accepted') is not True:
  raise ValueError('Unverified calibration record')
 rows=x['knots']
 def require(k,msg):
  if not k:raise ValueError(msg)
 require(len(rows)==7 and all(len(r)==3 and all(type(i)==int for i in r) for r in rows),'7 integer triples required')
 ma=x['limit_mA']
 z,v,scale=x['zero_count'],x['vdda_mV'],x['counts_per_A']
 require(all(type(i)==int for i in [ma,z,v,scale]) and 100<=ma<=1800 and ma%10==0 and 1800<=z<=2300 and 3100<=v<=3500 and 550<=scale<=710,'invalid power measurement data')
 require(0<=rows[0][0]<=600 and 6000<=rows[-1][0]<=6600,'measured span')
 require(3800<=abs(rows[-1][1]-rows[0][1])<=5750,'encoder span')
 sd=1 if rows[-1][1]>rows[0][1] else -1
 sp=1 if rows[-1][2]>rows[0][2] else -1
 for i,(g,a,p) in enumerate(rows):
  require(256<=a<=16127 and 500<=p<=2500,'encoder index inside stroke, or pulse out of bounds')
  if i:
   dg=g-rows[i-1][0];da=sd*(a-rows[i-1][1]);dp=sp*(p-rows[i-1][2])
   require(250<=dg<=1600 and 25<=dp<=650 and 130<=da<=1780 and 48*dg<=100*da<=129*dg,'knot order or slope')
 return 'constexpr gv5::Calibration cfg{true,%d,%d,%d,%d,{'%(z,v,scale,ma)+','.join('{%d,%d,%d}'%tuple(k) for k in rows)+'}};'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(*cmd):
 subprocess.run([str(x) for x in cmd],cwd=WORK,check=True)
def tool(name):
 p=ARM/('arm-none-eabi-'+name+'.exe')
 if p.exists():return str(p)
 return shutil.which('arm-none-eabi-'+name) or str(p)
def build(path=None,drive=False,load_only=False):
 if load_only and (path or drive):raise ValueError('load-only cannot enable PWM or use a servo calibration')
 WORK.mkdir(parents=True,exist_ok=True)
 OUT.mkdir(exist_ok=True,parents=True)
 variant='dummy-load-only' if load_only else 'calibrated' if drive else 'checked-sense' if path else 'monitor'
 target='GV5-F103-'+variant
 cpp=FW/'target/main.cpp'
 profile=WORK/'board_profile.hpp'
 profile.write_text('#pragma once\nnamespace gv5profile {\nconstexpr bool drive='+('true' if drive else 'false')+';\n'+'constexpr bool load_only='+('true' if load_only else 'false')+';\n'+config(path,drive)+'\n}\n',encoding='ascii')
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
 if drive and not path:raise RuntimeError('No uncalibrated actuation build')
 published=OUT if not load_only else WORK/'fixture-only'
 published.mkdir(exist_ok=True)
 for ext in ['hex','elf','bin']:shutil.copyfile(WORK/(target+'.'+ext),published/(target+'.'+ext))
 size=subprocess.check_output([tool('size'),str(elf)],text=True)
 log=dict(profile=variant,servo_drive_enabled=drive,compiler=subprocess.check_output([tool('gcc'),'--version'],text=True).splitlines()[0],
          cmsis=str(cmsis.relative_to(ROOT.parent)),binary_bytes=len(data),size=size.splitlines()[-1].split()[:5],
          sha256={x.name:sha(x) for x in [cpp,*sorted((FW/'shared').glob('*.hpp')),startup,ld,profile,elf,WORK/(target+'.bin'),WORK/(target+'.hex')]},
          passed=['ELF symbols','stack pointer','reset vector','HEX reimport'],not_tested=['board','CAN','actuator','encoder','power'])
 (ROOT/'reports'/('build-'+target+'.json')).write_text(json.dumps(log,indent=2),encoding='utf8')
 print(size,log['passed'])
if __name__=='__main__':
 a=argparse.ArgumentParser()
 a.add_argument('--calibration',type=Path)
 a.add_argument('--load-only',action='store_true',help='Isolated power fixture only. Disconnected servo, no PWM or motion APIs.')
 a.add_argument('--enable-drive',action='store_true',help='Use only a reviewed, measured calibration file. Does not flash.')
 args=a.parse_args()
 build(args.calibration,args.enable_drive,args.load_only)
