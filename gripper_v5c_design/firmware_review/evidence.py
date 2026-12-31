"""Pin the public manufacturer evidence to Git object IDs. Never execute vendor software.
The optional --fetch mode downloads public documents and code archives into work/source_audit only.
"""
from pathlib import Path
from collections import Counter
from urllib.parse import quote
import argparse,hashlib,json,csv,zipfile,re,subprocess
import fitz
ROOT=Path(__file__).resolve().parent
P=ROOT.parent
D=P/'work/source_audit'; D.mkdir(parents=True,exist_ok=True)
REPO='makerbase-motor/MKS-SERVO42D-57D'
WEB='https://github.com/'+REPO
API='https://api.github.com/repos/'+REPO
HEAD='b2797df7902ce9f1c1943187f4f0285502c2b729'
UP='6644959620682a41725c6e4f5a00ad39eee44a0d'
HIST='5c6d5b2e579b18d0465b2cb0d5a8ef44970bfdf8'
HKEY='User Manual/V1.0.9/MKS SERVO42&57D_CAN User Manual V1.0.9.pdf'
CURRENT=HKEY.replace('.pdf','_20261112.pdf')
def get(k):return json.loads((D/(k+'.json')).read_text('utf8'))
def ptr(head,path):return WEB+'/blob/'+head+'/'+quote(path,safe='/')
def fetch():
    import requests
    for n,h in [('tree',HEAD),('other_tree',UP),('tree_old',HIST),('comments','')]:
        url=API+('/git/trees/'+h+'?recursive=1'if h else'/issues/comments?per_page=100')
        path=D/(n+'.json')
        if path.is_file():continue
        resp=requests.get(url,timeout=30);resp.raise_for_status()
        path.write_text(json.dumps(resp.json(),ensure_ascii=False,indent=1),'utf8')
    for h,t,f in paths():
        if f.is_file():continue
        url='https://raw.githubusercontent.com/'+REPO+'/'+h+'/'+quote(t['path'],safe='/')
        r=requests.get(url,timeout=45);r.raise_for_status()
        verifyblob(t,r.content)
        f.write_bytes(r.content)
def rows(n,sha):
    doc=get(n);assert not doc['truncated'] and doc['sha']==sha
    return [t for t in doc['tree']if t['type']=='blob']
def paths():
    for t in rows('tree',HEAD):
        k=t['path'];n=k.rsplit('/',1)[-1]
        if k==CURRENT:yield HEAD,t,P/'work/supplier/canbook.pdf'
        elif k.endswith('.ino'):yield HEAD,t,D/('example_'+n)
        elif k=='README.md':yield HEAD,t,D/'README.orig.md'
        elif k.endswith('source code.zip') or (k.startswith('Hardware/') and '_CAN' in k):yield HEAD,t,D/n
        elif k.endswith('1.0.9.2(RS485 and CAN).rar'):yield HEAD,t,D/'control_1092.rar'
        elif k.endswith('20260822.bin'):yield HEAD,t,D/'IAP_S42_57D_20260822.bin'
    prior=next(t for t in rows('tree_old',HIST) if t['path']==HKEY)
    yield HIST,prior,D/'canbook_202512.pdf'
def verifyblob(info,contents):
    assert len(contents)==info['size']
    assert hashlib.sha1(b'blob '+str(len(contents)).encode()+b'\0'+contents).hexdigest()==info['sha'], info['path']
def inventory():
    results=[];pins=[];docs={};hardware={};archive=[]
    for h,t,f in paths():
        x=f.read_bytes();verifyblob(t,x)
        k=t['path']
        results.append([h,k,t['size'],t['sha'],hashlib.sha256(x).hexdigest(),ptr(h,k)])
        if k.endswith('.ino'):
            t0=x.decode('utf8',errors='replace')
            pins.append({'example':f.name,'has_0x38_literal':'0x38'in t0.lower(),'mentions_CAN':'CAN' in t0})
        if k.endswith('.bin'):iap={'bytes':len(x),'git_blob':t['sha'],'name':k,'sha256':hashlib.sha256(x).hexdigest(),'model_confirmation':False}
        if k.endswith('.zip'):
            with zipfile.ZipFile(f)as z:
                names=z.namelist()
                form=next(q for q in names if q.endswith('/Form1.cs'))
                code=z.read(form).decode('utf-8-sig')
                zlines=code.splitlines()
                assert 'using System.Windows.Forms;' in code and 'serialPort1' in code
                assert not any(q.lower().endswith(('.c','.cpp','.h','.s','.hex','.bin','.ld','.elf','.ioc','.uvprojx'))for q in names)
                codes={op:[n+1 for n,line in enumerate(zlines)if op in line.lower()]for op in ['0x31','0x38','0x40','0x83','0x98','0xf4']}
                assert codes['0x31'] and codes['0x83']and not codes['0x38']
                model_line=next((n+1,s) for n,s in enumerate(zlines)if 'string[] HardVersion' in s)
                model_names=re.findall('"([^"]+)"',model_line[1])
                assert 'SERVO28D_CAN'in model_names[6]
                src={'project':'Windows Forms / serial host example','zip_entry_count':len(names),'file':form,'hardware_table_line':model_line[0],
                     'hwID6':model_names[6],'opcode_literal_lines':codes,'is_driver_firmware':False}
        if k.endswith('.rar'):
            b=subprocess.check_output(['tar','-tf',str(f)],timeout=25)
            archive=[e.split('/')[-1]for e in b.decode('utf8',errors='ignore').splitlines() if not e.endswith('/')]
            assert sum(q.endswith('.exe') for q in archive)==2 and not any(q.lower().endswith('.bin')for q in archive)
        if k.startswith('Hardware/'):
            with fitz.open(f)as q:
                tokens=Counter(t[4] for page in q for t in page.get_text('words'))
                sku=k.split('SERVO')[1][:3]
                info={label:sorted(set(x for x in tokens if re.fullmatch(patt,x)))for label,patt in [('MCU',r'N32\w+'),('angle',r'MT6816.*'),('CAN',r'TJA1051.*'),('amplifier',r'GS8632'),('switch',r'AP[0-9A-Z]+'),('shunt',r'0\.0\dΩ')]}
                info['xtal_8MHz_label']='8MHZ'in tokens
                info['net_labels']={n:tokens[n] for n in ('currentA','currentB','vBus','CAN_TX','CAN_RX','SPI_CLK','OSC_IN','OSC_OUT')}
                hardware[sku]=info
        if k in [HKEY,CURRENT]:
            with fitz.open(f) as pdf:
                a=[' '.join(pg.get_text().split()) for pg in pdf]
                version='2025' if h==HIST else '2026'
                docs[version]={'pages':len(pdf),'created':pdf.metadata.get('creationDate'),'url':ptr(h,k),
                  'v109_tag':'Nov-2025' if 'Nov-2025'in a[1]else 'Sep-2026' if 'Sep-2026'in a[1]else 'unknown',
                  'pages_for':{q:[j+1 for j,page in enumerate(a)if q in page]for q in ['S28D_CAN','31H','38H','I_ACT','V_ACT','98H','9DH','F4H','3EH']}}
        if k=='README.md': assert 'Nov-2025' in x.decode()
    assert len(pins)==14 and hardware['28D']['MCU']==hardware['42D']['MCU']==['N32L403KBQ7']
    assert hardware['57D']['MCU']==['N32L406CBL7'] and not hardware['28D']['xtal_8MHz_label'] and hardware['42D']['xtal_8MHz_label']
    assert docs['2025']['pages']==106 and docs['2026']['pages']==118 and not docs['2025']['pages_for']['38H'] and docs['2026']['pages_for']['38H']==[40]
    assert (D/'MKS SERVO28D_CAN V1.0_002 Schematic.pdf').read_bytes()==(P/'work/supplier/can28.pdf').read_bytes()
    # Compare both trees without suggesting a model match from the name or hardware similarities.
    tree_summary={}
    for key,ref in [('tree',HEAD),('other_tree',UP)]:
        z=rows(key,ref)
        bins=[t for t in z if t['path'].endswith('.bin')]
        assert len(bins)==1 and bins[0]['sha']==iap['git_blob']
        tree_summary[key]={'sha':ref,'files':len(z),'binary_path':bins[0]['path'],'binary_blob':bins[0]['sha'],
          'plain_driver_c_cpp':[t['path']for t in z if t['path'].lower().endswith(('.c','.cpp','.h','.hpp','.s','.ioc','.ld','.uvprojx'))],
          'arduino_examples':len([t for t in z if t['path'].lower().endswith('.ino')]),
          'stm32_placeholder_bytes':[t['size']for t in z if 'STM32 Example Code/' in t['path']]}
    owner={}
    for t in get('comments'):
        number=t['issue_url'].split('/')[-1]
        if t['user']['login']=='makerbase-motor'and t['author_association']=='OWNER'and number in ['30','33','36','37','38','39','42']:
            owner[number]={'url':t['html_url'],'utc':t['created_at']}
    assert len(owner)==7
    with (ROOT/'manifest.csv').open('w',encoding='utf-8-sig',newline='')as f:
        w=csv.writer(f);w.writerow(['仓库版本','公开路径','字节','Git 对象','SHA256','原址']);w.writerows(results)
    result=dict(master=HEAD,history=HIST,upgrade_branch=UP,repository_snapshots=tree_summary,
      vendor_files_verified=len(results),driver_firmware_source_found=False,old_host=src,host_1092_archive=archive,
      public_iap=iap,examples=pins,owner_comments=owner,can_manuals=docs,schematics=hardware)
    (ROOT/'evidence.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),'utf8')
    print('PASS public objects',len(results),'owner comments',len(owner),'CAN manuals',[(d['v109_tag'],d['pages'],d['pages_for']['38H'])for d in docs.values()])
if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--fetch',action='store_true')
    if ap.parse_args().fetch:fetch()
    inventory()
