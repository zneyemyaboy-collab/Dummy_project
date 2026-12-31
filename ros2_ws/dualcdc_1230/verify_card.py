"""Read-only K230 U-Boot media check. No erase, flash, configuration write, or reboot command."""
from pathlib import Path
import json,struct,time,hashlib
import usb.core,usb.util,libusb_package

root=Path(__file__).resolve().parents[2]
qa=Path(__file__).resolve().parent
job=root/'K230_Dummy_USB/build/dualcdc_1230'
capacity=31273779200
step=128*1024**2

def require(test,detail):
    if not test:raise RuntimeError(detail)

def verify():
    copy=json.loads((qa/'raw_copy.json').read_bytes())
    raw=job/'wrist_original_31273779200.img'
    require(raw.stat().st_size==capacity==copy['bytes'] and copy['name']==raw.name,'Incomplete raw copy')
    devs=list(usb.core.find(find_all=True,idVendor=0x29f1,idProduct=0x0230,backend=libusb_package.get_libusb1_backend()))
    require(len(devs)==1,'Ambiguous USB target')
    dev=devs[0]
    require(dev.bus==2 and tuple(dev.port_numbers)==(2,2),'USB path changed')
    try:
        interface=dev.get_active_configuration()[(0,0)]
        ends=[e for e in interface if usb.util.endpoint_type(e.bmAttributes)==2]
        rx,=[e for e in ends if e.bEndpointAddress&128]
        tx,=[e for e in ends if not (e.bEndpointAddress&128)]
        version=bytes(dev.ctrl_transfer(0xc0,0,1,0,4,timeout=1500))
        require(len(version)==4 and 2<=int.from_bytes(version,'little')<100,'No media verification support')
        print('loader',int.from_bytes(version,'little'),flush=True)

        def read_command(cmd,payload):
            expected={0x10:16,0x11:32,0x25:48}[cmd]
            packet=struct.pack('<HHH',cmd,0,len(payload))+payload.ljust(54,b'\0')
            require(len(packet)==60 and tx.write(packet,timeout=3000)==60,'Short read request')
            res=bytes(rx.read(60,timeout=300000))
            require(len(res)>=6+expected and struct.unpack('<HHH',res[:6])==(cmd|0x8000,1,expected),'Invalid device response')
            return res[6:6+expected]

        read_command(0x10,bytes([2,255]))
        n,sector,erase,bits=struct.unpack('<QQQQ',read_command(0x11,b''))
        require(n==capacity and sector==512,'Medium changed')
        started=time.monotonic()
        whole=hashlib.sha256()
        with raw.open('rb') as stream,(qa/'sectors.jsonl').open('x',encoding='utf8') as out:
            for addr in range(0,capacity,step):
                count=min(capacity-addr,step)
                received=read_command(0x25,struct.pack('<QQ',addr,count))
                reread,elapsed=struct.unpack('<QQ',received[32:])
                require(reread==count,'Incorrect verify size')
                h=hashlib.sha256()
                for i in range(0,count,1048576):
                    data=stream.read(min(1048576,count-i))
                    require(len(data)==min(1048576,count-i),'Short backup')
                    h.update(data)
                    whole.update(data)
                require(h.digest()==received[:32],f'Verification failed at {addr}')
                row=dict(offset=addr,bytes=count,sha256=h.hexdigest(),device_ms=elapsed)
                out.write(json.dumps(row)+'\n')
                out.flush()
                if addr%(step*8)==0:print(addr+count,round(time.monotonic()-started,1),flush=True)
            require(whole.hexdigest()==copy['sha256'],'Local backup changed')
        record=dict(bytes=capacity,sha256=whole.hexdigest(),verified=True,method='K230 VERIFY_LBA full card',finished=time.strftime('%Y-%m-%d %H:%M:%S'))
        (qa/'verified_card.json').write_text(json.dumps(record,indent=2),encoding='utf8')
        print(record,flush=True)
    finally:
        usb.util.dispose_resources(dev)

if __name__=='__main__': verify()
