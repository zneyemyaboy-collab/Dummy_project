"""Read local design files and check the Ch0/REF wiring assumptions. No serial or USB I/O."""
import csv, json, pathlib, sys, urllib.parse, re, xml.etree.ElementTree as ET
out=pathlib.Path(__file__).resolve().parent
root=out.parent
sys.path.insert(0,str(root/'gripper_v4s_design/power'))
import altium_audit as audit
rows=[]
for design in ['motor35','motor42','ref-controller']:
    d=audit.pc(design)
    if design!='ref-controller':
        assert d['P1'][2]==d['P2'][2]==dict(zip('123456',['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']))
        assert d['P3'][2]['5']==d['U3'][2]['42']=='UART1_TX'
        assert d['P3'][2]['6']==d['U3'][2]['43']=='UART1_RX'
        assert d['U1'][0]==d['U2'][0]=='TB67H450FNG'
        assert d['U8'][0]=='MT6816' and d['U3'][0]=='STM32F103CBT6' and d['U5'][0]=='SN65HVD232D'
        for pin in ['1','2','3','4','5','6']:
            n=d['P3'][2][pin]
            assert n==['GND','SWCLK','SWDIO','GND','UART1_TX','UART1_RX'][int(pin)-1]
        select=['P1','P2','P3','U1','U2','U3','U5','U6','U7','U8','S1','R12','R20']
    else:
        assert d['P3'][2]['2']==d['U12'][2]['17']=='PWM_A2_1'
        assert d['P2'][2]['5']==d['U12'][2]['42']=='UART1_Tx_1'
        assert d['P2'][2]['6']==d['U12'][2]['43']=='UART1_Rx_1'
        select=['P1','P2','P3','R27','R29','U12','J1']
    for des in select:
        ident,case,pins=d[des]
        for n,net in pins.items():rows.append((design,des,ident,case,n,net))
with (out/'board-nets.csv').open('w',encoding='utf-8-sig',newline='') as f:
    w=csv.writer(f);w.writerow(['任同学版工程','位号','型号或库元件','封装','焊盘','原PCB网络']);w.writerows(rows)
print('pads:',len(rows))
vm=next(root.glob('*/SwitchPi_dummy/*/SwitchPi_dummy.vbox'))
vols=[vm.parent/e.get('location') for e in ET.parse(vm).getroot().iter() if e.tag.endswith('}HardDisk')]
print('VirtualBox files present',sum(p.exists() for p in vols),'/',len(vols))
for f in re.findall(r'\]\(([^)]+)\)',(out/'README.md').read_text(encoding='utf-8')):
    if f.startswith('https://'):continue
    path=(out/urllib.parse.unquote(f.split('#')[0]))
    assert path.exists(),path
print('local links pass')
