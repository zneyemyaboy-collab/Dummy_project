"""Offline integrity and data lineage checks. No instruments required."""
from pathlib import Path
import os,json,csv,gzip,hashlib,base64,re,sys,platform
from collections import Counter
os.environ['OPENBLAS_NUM_THREADS']='1'
import numpy as np
import fitz,pypdf
from make_models import ROOT as p,RESULTS as d
def sha(x):return hashlib.sha256(x.read_bytes()).hexdigest()
def rows(n):return list(csv.DictReader((d/(n+'.csv')).open(encoding='utf-8-sig')))
def load(n):return json.loads((d/(n+'.json')).read_text('utf8'))
def main():
    for rec in load('layout'):
        t=rec['name']
        u=json.loads((d/(t+'-structure.txt')).read_text('utf-8-sig'))
        assert u['componentCount']==rec['component_count']and u['connectionCount']==rec['connections']
        assert u['braceBalance']==0 and not u['missingReferences'] and not u['duplicateTerminals']
        assert not u['cscriptCount'] and u['outputTerminalPresent'] and u['fromCount']==u['gotoCount']
    page=(p/'28D-交互波形.html').read_text('utf8')
    arr=json.loads(page.split('<script id="bundle" type="application/json">',1)[1].split('</script>',1)[0])
    assert len(arr)==len(load('cases'))==52
    npoints=0
    for packaged,m in zip(arr,load('cases')):
        assert packaged['id']==m['id']
        assert sha(p/(m['model']+'.plecs'))==m['sha256']
        f=d/m['file']
        assert gzip.decompress(base64.b64decode(packaged['wave']))==f.read_bytes()
        a=np.loadtxt(f,delimiter=',',skiprows=1)
        assert a.shape==(m['points'],1+len(m['channels'])) and np.isfinite(a).all()
        assert np.all(np.diff(a[:,0])>=0)
        assert np.allclose(m['final'],a[-1,1:],atol=1e-8)
        npoints+=len(a)
    assert len(rows('numeric_checks'))==105 and all(x['passed']=='True'for x in rows('numeric_checks'))
    assert all(x['passed']=='True'for x in rows('numeric_checks') if x['comparison'].startswith('step_halved'))
    assert len(rows('motion'))==144 and sum(x['fault']=='Timeout'for x in rows('motion'))==5
    assert len(rows('confirmed_segments'))==48 and sum(x['completed']=='1' for x in rows('confirmed_segments'))==8
    assert not any(x['second_authorized']=='1' for x in rows('confirmed_segments') if x['scenario']!='independent_confirmation')
    assert len(rows('faults'))==60 and sum(x['off']=='1'for x in rows('faults')if x['case']=='short_spike')==1
    assert len(rows('can_line'))==67 and len(rows('electrothermal'))==54
    pi=rows('pi_reference');assert len(pi)==243 and len(rows('pi_unreached'))==20 and sum(x['steady_magnitude_reaches_90']=='False'for x in pi)==27
    assert load('viewer')['cases']==52 and not load('viewer')['errors']
    assert not json.loads((p.parent/'reports/zRed-J6.json').read_text('utf8'))['power_release']
    assert not json.loads((p.parent/'reports/tests.json').read_text('utf8'))['on_hardware']
    assert json.loads((p.parent/'output/calibration/28D-blank.json').read_text('utf8'))['origin']=='UNMEASURED'
    pdf=p/'28D-zRed-仿真报告.pdf'
    with fitz.open(pdf)as doc:
        assert len(doc)==10 and len(doc[-1].get_links())==8
        assert all(len(pg.get_text())>=165 for pg in doc)
        assert all(0<=b[0]<b[2]<=1100.5 and 0<=b[1]<b[3]<=770.5 for pg in doc for b in pg.get_text('blocks'))
    u=pypdf.PdfReader(pdf)
    assert len(u.pages)==10 and len(u.outline)==10 and '65 mm' in u.pages[6].extract_text()
    report={'scope':'offline only, logic and electrical models, hardware release is false',
      'hardware_release':False,'engine':'PLECS Standalone 4.8.2 via localhost XML-RPC',
      'python':platform.python_version(),'model_counts':dict(Counter(x['model']for x in arr)),
      'points':npoints,'trace_hash_comparisons':len(arr),'numeric_matches':105,
      'step_halving_comparisons':sum(r['comparison'].startswith('step_halved') for r in rows('numeric_checks')),
      'unreached_90':20,'one_step_motion_timeouts':5,'confirmed_retests':48,'bus_faults_and_contact':60,'files_checked':True}
    (d/'integrity.json').write_text(json.dumps(report,indent=2),'utf8')
    print(json.dumps(report,ensure_ascii=False))
    files=sorted(x for x in p.rglob('*') if x.is_file() and x.name!='核对表.csv' and '__pycache__'not in x.parts and 'extra' not in x.relative_to(p).parts)
    with (p/'核对表.csv').open('w',encoding='utf-8-sig',newline='')as stream:
        w=csv.writer(stream);w.writerow(['相对路径','字节','SHA256']);w.writerows([[x.relative_to(p).as_posix(),x.stat().st_size,sha(x)] for x in files])
    print('files:',len(files))
if __name__=='__main__':main()
