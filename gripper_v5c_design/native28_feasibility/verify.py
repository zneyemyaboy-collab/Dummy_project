"""Local host test + ARM object compilation against NSING's official pinned DFP. No programmer."""
from pathlib import Path
from hashlib import sha256
import subprocess,os,zipfile,json
D=Path(__file__).resolve().parent
W=D.parent/'work/source_audit/native28'
O=W/'build';O.mkdir(exist_ok=True,parents=True)
PACK=W/'NSING.N32L40x_DFP.1.0.2.pack'
URL='https://www.nsing.com.sg/public/uploads/armpacks/'+PACK.name
HASH='25aad277443ce25cb908852f40ddbdf4bb70ca7ef320a40e7b5e0b205ea15259'
DRIVERS=['adc','tim','spi','can','gpio','rcc']
def run(*args):
    x=subprocess.run([str(t)for t in args],cwd=O,capture_output=True,text=True,errors='replace',timeout=90)
    if x.returncode!=0: raise RuntimeError((x.returncode,x.stdout[-220:],x.stderr[:1190]))
    return x.stdout.strip()
def main():
    if not __debug__:raise RuntimeError('Use Python without -O')
    if not PACK.is_file():
        import requests
        r=requests.get(URL,timeout=45);r.raise_for_status()
        assert sha256(r.content).hexdigest()==HASH
        PACK.write_bytes(r.content)
    assert sha256(PACK.read_bytes()).hexdigest()==HASH
    with zipfile.ZipFile(PACK)as z:
        for member in z.namelist():
            path=Path(member)
            if not (member.startswith('firmware/CMSIS/')or member.startswith('firmware/n32l40x_std_periph_driver/')):continue
            if path.suffix!='.h' and path.name not in ['n32l40x_'+q+'.c'for q in DRIVERS]:continue
            assert not path.is_absolute()and (O/path).resolve().is_relative_to(O.resolve())
            (O/path).parent.mkdir(parents=True,exist_ok=True);(O/path).write_bytes(z.read(member))
    common=['-std=c11','-Wall','-Wextra','-Werror','-O2']
    exe=O/'feedback_checks.exe'
    run('gcc',*common,'-static',D/'sample28.c',D/'check_host.c','-o',exe)
    checks=run(exe);print('PC',checks,flush=True)
    tools=Path(os.getenv('ARM_GCC_BIN',Path.home()/'AppData/Local/Programs/arm-gnu-toolchain/12.3/bin'))
    arm=tools/'arm-none-eabi-gcc.exe';nm=tools/'arm-none-eabi-nm.exe'
    opts=['-mcpu=cortex-m4','-mthumb','-mfloat-abi=hard','-mfpu=fpv4-sp-d16','-ffreestanding','-ffunction-sections','-fdata-sections','-DN32L40X','-c',
          '-Ifirmware/CMSIS/device','-Ifirmware/CMSIS/core','-Ifirmware/n32l40x_std_periph_driver/inc']
    for f in ['n32l403_check','sample28']:
        run(arm,*common,*opts,D/(f+'.c'),'-o',f+'.o')
    for name in DRIVERS:
        f='n32l40x_'+name
        run(arm,'-std=c11','-O2',*opts,'firmware/n32l40x_std_periph_driver/src/'+f+'.c','-o',f+'.o')
    obj={k:run(tools/'arm-none-eabi-size.exe',k+'.o').splitlines()[-1].split()[:3]for k in ('sample28','n32l403_check')}
    symbols=run(nm,'--defined-only','sample28.o','n32l403_check.o')
    assert ' sample28' in symbols and all(k not in symbols for k in [' main','Reset_Handler','CAN_Transmit','TIM_Enable','GPIO_Init'])
    assert not any(O.glob('*.bin')) and not any(O.glob('*.hex'))
    print('ARM',obj,'vendor objects',DRIVERS,flush=True)
    data=dict(target='N32L403KBQ7 / Cortex-M4F',compiler=run(arm,'--version').splitlines()[0],source=URL,sha256=HASH,host=checks,arm_objects_text_data_bss=obj,
              compiled_driver_sources=DRIVERS,linked_firmware=False,flash_access=False,hardware_IO=False,real_measurements=False,
              file_sha256={k.name:sha256(k.read_bytes()).hexdigest()for k in sorted(D.iterdir())if k.suffix in ('.c','.h','.py')})
    (D/'checks.json').write_text(json.dumps(data,indent=2)+'\n','utf8')
if __name__=='__main__':main()
