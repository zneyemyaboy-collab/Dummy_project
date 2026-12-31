"""Offline inspection of the zRed/AUK wrist. Reads archives into memory. No device access.
Run from any directory with Python, olefile and openpyxl. Requires tar.exe with RAR support.
The Gerber comparison uses flashes and straight stroke geometry, not a current-rating model.
"""
from pathlib import Path
from collections import defaultdict
from zipfile import ZipFile
from itertools import chain
import csv,hashlib,io,json,math,re,struct,subprocess
import olefile,openpyxl
import check_source as src
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT.parent
REN=next(BASE.glob("1.Dummy*/*/5.Bom")).parent
HW=REN/"1.Hardware"
AUK=BASE/"dummy-auk/dummy-auk/hardware"
REPORT=ROOT/"reports"/"zRed-J6.json"
UNIT=0.000254  # millimetres per Gerber integer for inch 2:5 (1/100 mil)
PINS=['VCC_IN','VCC_IN','CAN_L','CAN_H','PGND','PGND']
OTHER=['VCC_IN','VCC_IN','PGND','PGND','CAN_L','CAN_H']
def sha(data):return hashlib.sha256(data).hexdigest()
def rel(path):return path.relative_to(BASE).as_posix()
def records(o,kind):
    """Altium v6 primitives. Validate stream size, object type and count."""
    key={'Pads':2,'Vias':3,'Tracks':4}[kind]
    b=o.openstream(kind+"6/Data").read()
    i=count=0
    while i<len(b):
        assert b[i]==key,(kind,i,b[i])
        i+=1;s=[]
        for _ in range(6 if key==2 else 1):
            n=struct.unpack_from('<I',b,i)[0];i+=4
            assert i+n<=len(b)
            s.append(b[i:i+n]);i+=n
        count+=1
        yield (s[4],s[0][1:].decode("latin-1")) if key==2 else (s[0],"")
    assert count==struct.unpack_from('<I',o.openstream(kind+'6/Header').read())[0]
def sources():
    for name,sub in [('Motor-35','motor35'),('Motor-42','motor42'),('REF-Base','ref-controller')]:
        d=HW/sub
        f=next(d.glob('PCB*/'+name+'.PcbDoc'))
        yield name,'source',f,f.read_bytes()
        if name.startswith('Motor'):
            f=next(d.glob('*焊盘更改版*.rar'))
            data=subprocess.check_output(['tar','-xOf',str(f)])
        else:
            f=d/'REF_V1.01.zip'
            with ZipFile(f)as z:data=z.read('REF-Base.PcbDoc')
        yield name,'changed',f,data
def pcb(f,raw):
    with olefile.OleFileIO(io.BytesIO(raw))as o:
        b=dict(it.split('=',1) for it in o.openstream('Board6/Data').read()[4:].decode('latin-1').split('|') if '='in it)
        origin=[float(b[x][:-3])*100 for x in ('ORIGINX','ORIGINY')]
        def pos(s,i=13):return tuple(round(v/100-t,3) for v,t in zip(struct.unpack_from('<ii',s,i),origin))
        n=[r['NAME']for r in src.rows(o,'Nets6')]
        c=src.rows(o,'Components6')
        pads={};pins=defaultdict(dict);vias=[];tracks=[];polys=defaultdict(list)
        for s,pin in records(o,'Pads'):
            ni,_,ci=struct.unpack_from('<HHH',s,3)
            if ci==65535:continue
            ref=c[ci]['SOURCEDESIGNATOR']
            net=n[ni]if ni!=65535 else 'NC'
            if ref in ('P1','P2','P3'):pins[ref][int(pin)]=net
            if ref in ('P1','P2','P3','U5','U11','D1','D2','R12','R24','S1','C11','C27','C28','R20','U12'):
                pads[ref+'.'+pin]={'net':net,'xy':pos(s),'layer':s[0]}
        for s,_ in records(o,'Vias'):
            if (ni:=struct.unpack_from('<H',s,3)[0])!=65535 and 'CAN'in n[ni]:vias.append({'net':n[ni],'xy':pos(s)})
        for s,_ in records(o,'Tracks'):
            ni=struct.unpack_from('<H',s,3)[0]
            if ni==65535:continue
            if n[ni] in ('CAN_L','CAN_H','CAN1_L_1','CAN1_H_1'):
                tracks.append((n[ni],s[0],pos(s),pos(s,21)))
        for z in src.rows(o,'Polygons6'):
            if 0<=int(z['NET'])<len(n) and n[int(z['NET'])] in ('PGND','GND','VCC_IN'):
                polys[n[int(z['NET'])]].append(z['LAYER'])
        return {'source':rel(f),'file_sha256':sha(f.read_bytes()),'pcb_sha256':sha(raw),
                'pin_order':{r:[x[k]for k in sorted(x)]for r,x in pins.items()},
                'pads':pads,'can_vias':vias,'tracks':tracks,
                'pour_layers':{net:sorted(set(z))for net,z in polys.items()},
                'stack_nominal_mil':{str(i):b.get('LAYER'+str(i)+'COPTHICK')for i in [1,2,3,32]}}
def gerber(b):
    """Collect centerline segments outside pours and pad/via flashes. No arc approximation."""
    data=b.decode('latin-1').replace('\r','')
    assert '%FSLAX25Y25*%'in data and '%MOIN*%'in data
    x=y=0;region=False;dark=True;linear=True;segments=[];flashes=[]
    for row in data.splitlines():
        if row.startswith('%LP'):dark=row.startswith('%LPD')
        if row=='G36*':region=True
        if row=='G37*':region=False
        if row in ('G01*','G02*','G03*'):linear=row=='G01*'
        if row.startswith(('X','Y','D01*','D02*','D03*')):
            old=x,y
            if m:=re.search('X(-?[0-9]+)',row):x=int(m[1])
            if m:=re.search('Y(-?[0-9]+)',row):y=int(m[1])
            if not region and dark:
                if row.endswith('D03*'):flashes.append((x,y))
                elif row.endswith('D01*') and linear:segments.append((old,(x,y)))
    return segments,flashes
def read_cam(z,prefix):
    out={};hashes={}
    for ext,idx in [('GTL',1),('G1',2),('G2',3),('GBL',32)]:
        name=prefix+'.'+ext
        if name not in z.namelist():continue
        b=z.read(name);hashes[name]=sha(b)
        out[idx]=gerber(b)
    return out,hashes
def score(d,cam):
    # G-code images contain rounded integer coordinates, allow 3 x 0.254 microns.
    def close(a,b):return math.dist(a,b)<=3.
    by_net=defaultdict(lambda:[0,0])
    for net,layer,p,q in d['tracks']:
        lines=cam.get(layer,([],[]))[0]
        by_net[net][1]+=1
        if any((close(p,a) and close(q,b))or(close(p,b)and close(q,a))for a,b in lines):by_net[net][0]+=1
    return {k:{'direct_matches':v[0],'source_segments':v[1]}for k,v in by_net.items()}
def touches(d,cam,ref):
    ans={}
    for i in range(1,7):
        target=d['pads'][f'{ref}.{i}']['xy']
        flashes=[lay for lay,(_,fl) in cam.items()if any(math.dist(pos,target)<4 for pos in fl)]
        hits=[lay for lay,(lines,_) in cam.items() if any(min(math.dist(a,target),math.dist(b,target))<4 for a,b in lines)]
        ans[str(i)]={'flash_layers':flashes,'straight_tracks_at_center':hits}
    return ans
def all_cam():
    for collection,store in [('Ren',HW),('AUK',AUK)]:
        for name,sub in [('Motor-35','motor35'),('Motor-42','motor42'),('REF-Base','ref-controller')]:
            zf=next((store/sub).glob('*Gaber.zip' if collection=='Ren' and name.startswith('Motor')else '*gerber.zip'))
            with ZipFile(zf)as z:
                for fn in z.namelist():
                    if fn.endswith(name+'.GBL'):
                        cam,h=read_cam(z,fn[:-4])
                        yield collection,name,zf,fn[:-4],cam,h
def run():
    result={'live_measurement':False,'power_release':False,'pcb':{},'gerber':[]}
    boards=result['pcb']
    for name,rev,f,data in sources():
        d=pcb(f,data)
        boards.setdefault(name,{})[rev]=d
        if name.startswith('Motor'):
            assert d['pin_order']['P1']==d['pin_order']['P2']==(PINS if rev=='source'else OTHER)
            for ref,signal in {'S1.5':'CAN_L','R12.1':'CAN_H','R12.2':'NetR12_2','S1.4':'NetR12_2','U5.6':'CAN_L','U5.7':'CAN_H','D1.1':'VCC_IN','D1.2':'VCC'}.items():
                assert d['pads'][ref]['net']==signal,(name,rev,ref)
        else:
            assert d['pin_order']['P1']==[s.replace('CAN_L','CAN1_L_1').replace('CAN_H','CAN1_H_1').replace('PGND','GND') for s in (PINS if rev=='source'else OTHER)]
    for folder,name,zf,prefix,cam,h in all_cam():
        match={x:score(b,cam)for x,b in boards[name].items()}
        target='P1' if name=='REF-Base'else 'P2'
        t=touches(boards[name]['source'],cam,target)
        print(folder,prefix,'pin hits',[(i,k['straight_tracks_at_center']) for i,k in t.items() if k['straight_tracks_at_center']], 'matched',[(v['direct_matches'],v['source_segments'])for m in match.values()for v in m.values()])
        result['gerber'].append({'family':folder,'file':rel(zf),'prefix':prefix,'sha256':h,'board':name,'can_segments':match,'traces_at_pad_centers':{target:t}})
    result['notes']=['Layer 1 top, 2 G1, 3 G2, 32 bottom. Centerline units 0.000254 mm.','Matching Gerber traces establish layout evidence only. No built-unit current rating or test data.']
    return result
def evidence(r):
    ref=ROOT/'work/supplier'
    items=[REN/'dummy使用指南v1.3.pdf',AUK/'dummy_boards_manual.pdf',AUK/'motor35/README.md',
           BASE/'dummy-for-classmates-version-master/dummy使用指南_V3.0.7.pdf',
           next((REN/'5.Bom').glob('*_bom.xlsx')),ref/'can28.pdf',ref/'canbook.pdf',
           REN/'2.Firmware/dummy-35motor-fw/Ctrl/Motor/motor.cpp',
           REN/'2.Firmware/dummy-35motor-fw/UserApp/protocols/interface_can.cpp',
           BASE/'K230_Dummy_USB/firmware/dummy-ref-core-fw/Core/Src/adc.c',
           BASE/'K230_Dummy_USB/firmware/dummy-ref-core-fw/UserApp/protocols/cmd_protocol.cpp']
    r['references']={rel(f):sha(f.read_bytes())for f in items}
    assert r['references'][rel(ref/'can28.pdf')]=='5679e62b5ab915eea259b8695129ea0462777bd79df79f254e1d965795e2242c'
    assert r['references'][rel(ref/'canbook.pdf')]=='7342b712165a1cb63d753682fea34b010372b1611f41c7c3a5fec6c0713cdcd1'
    book=openpyxl.load_workbook(items[4],read_only=True,data_only=True)
    r['bom_cells']={}
    for sh,rows in [('其它',[11,12,13]),('Motor-35',[23,25,26]),('Motor-42',[19,21,22]),('REF',[50,53]),('一键购买版443元',[34,55])]:
        for j,row in enumerate(book[sh].values,1):
            if j in rows:
                # Store only assembly evidence. Do not include personal purchase links.
                fields=[str(v).strip()for v in row if v is not None and 'http' not in str(v)]
                r['bom_cells'][f'{sh}/{j}']=fields[:(3 if sh=='其它'else 8)]
    book.close()
    for key,term in [('其它/11','24v 6a'),('其它/12','22AWG'),('其它/13','22AWG'),('Motor-35/23','120R'),('REF/50','120R/NC'),('一键购买版443元/55','C7429537')]:
        assert term in ' '.join(r['bom_cells'][key]),key
    assert '1007/26' in items[2].read_text('utf8') and '3A' in items[2].read_text('utf8')
    p=r['pcb']['Motor-35']['source']['pads']
    assert p['P2.1']['xy'][1]>p['P2.6']['xy'][1] and p['P2.1']['xy'][0]>p['P3.1']['xy'][0]
    assert p['P1.1']['xy'][1]>p['P2.1']['xy'][1]>p['S1.1']['xy'][1]
    for name,expected in [('Motor-35',79),('Motor-42',89)]:
        rows=[v for v in r['gerber'] if v['board']==name]
        assert len(rows)==2 and {v['family']for v in rows}=={'AUK','Ren'}
        for v in rows:
            s=v['can_segments']['source']
            assert sum(x['direct_matches']for x in s.values())==sum(x['source_segments']for x in s.values())==expected
            assert all(vv['direct_matches']<vv['source_segments'] for vv in v['can_segments']['changed'].values())
            ports=v['traces_at_pad_centers']['P2']
            assert [i for i,u in ports.items() if u['straight_tracks_at_center']]==['3','4']
    r['wire_sensitivity_only']={'assumed_one_way_m':2,'assumed_added_amperes':1,
        'reference':'https://www.onamba.co.jp/products/wire-cable-products/767/',
        'conditions':'20 C, assumed 2 identical wires per polarity, excludes all connector and PCB resistance, other loads not included',
        'UL1007':{str(gauge):{'ohms_per_km':rho,'additional_drop_V':round(2*2/2*rho/1000,4)}for gauge,rho in [(26,140),(22,59.5)]}}
    table=ROOT/'output/接口/CAN-只读联调表.csv'
    with table.open(encoding='utf-8-sig',newline='')as fd:
        rows=list(csv.reader(fd))
    assert '现场' in rows[0][-1] and len(rows)==16
    r['field_rows_present']=sum(bool(row[-1].strip())for row in rows[1:])
    r['scope']='zRed v1.3 J6 Motor-35 P2. No COM, USB, CAN or instrument commands.'
    r['field_values']={'supply_nominal_V':None,'inlet_peak_V':None,'inlet_min_V':None,'first_link_current_A':None,'gripper_input_current_A':None}
    r['physical_verification_required']=True
    return r
if __name__=='__main__':
    data=evidence(run())
    REPORT.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf8')
