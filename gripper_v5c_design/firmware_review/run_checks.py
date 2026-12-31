"""Reproduce project-local checks with cached public sources. No board or programmer I/O.
Default verifies current saved outputs, --rebuild reproduces all host tests and observation builds.
"""
from pathlib import Path
import json,hashlib,subprocess,sys,os,re,csv,argparse
D=Path(__file__).resolve().parent
P=D.parent
G=D/'guarded'
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def read(f):return f.read_text('utf8')
def data(s):return json.loads(read(D/s))
def launch(name,driver=None):
    print(name,flush=True)
    args=[sys.executable,'-X','utf8','-u'] if driver is None else [driver]
    subprocess.run([*args,str(D/name)],cwd=D,check=True,timeout=680)
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--rebuild',action='store_true')
    opt=parser.parse_args()
    if not __debug__:raise RuntimeError('Disable Python optimization to run checks')
    os.environ.update(PYTHONUTF8='1',OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
    if opt.rebuild:
        for s in ['evidence.py','rebuild.py','compare.py','regression.py','retest.py','refresh.py','guard.py','dense.py','integrate.py','interop.py']:
            launch(s)
    launch('decoder_test.js','node')
    launch('summary_verify.py');launch('feasibility.py')
    if opt.rebuild:launch('report.py')
    from fitz import open as pdf_open
    report=D/'output/pdf/B-28D-源码与可行性核查.pdf'
    stats={};info=data('guarded/integration.json')
    assert info['ambiguous_identity_pc_cases']==256
    assert 'PASS' in info['host_tests']['dispatcher']and not info['device_io']and not info['motion_binary']
    assert data('decoder_checks.json')['tests']==3662
    assert data('interop.json')['files']==22
    assert info['patch_sha256']==sha(G/'REF-observe-review.patch')
    subprocess.run(['git','-C',str(P),'apply','--check',str(G/'REF-observe-review.patch')],check=True)
    with pdf_open(report)as pdf:
        assert len(pdf)==len(pdf.get_toc())==8
        t=[];ln=[]
        for j,page in enumerate(pdf):
            tx=page.get_text();t.append(tx)
            assert '\ufffd' not in tx and '2026-12-29'in tx
            for block in page.get_text('blocks'):
                assert page.rect.contains(block[:4]),(j,block[:4])
            for item in page.get_links():
                assert page.rect.contains(item['from'])
                assert item['uri'].startswith('https://')
                ln.append(item['uri'])
        assert len(ln)>=18
        text=''.join(t)
        for tag in ['0x38','16,384','28D','20,546','4,304','9,744','11.06','13.08','36.8',f"{info['image']['bytes']:,}"]:
            assert tag in text,tag
        stats.update(pages=len(pdf),pdf_links=len(ln),pdf_sha256=sha(report))
    doc=read(D/'README.md')
    assert f"{info['image']['bytes']:,}" in doc
    links=re.findall(r'\]\(([^)]+)\)',doc)
    local=[s for s in links if not s.startswith(('https://','http://','#'))]
    assert all((D/s.split('#')[0]).exists() for s in local),[s for s in local if not(D/s).exists()]
    stats.update(local_references=len(local))
    for path in [P/'README.md',P/'commissioning/README.md',P/'commissioning/28D-反馈核查.md',P/'ref/接入说明.md',P/'standard_shaft/README.md']:
        targets=[t for t in re.findall(r'\]\(([^)]+)\)',read(path)) if 'firmware_review/' in t]
        assert targets and all((path.parent/t).exists() for t in targets)
    html=read(D/'28D-CAN回包核查.html')
    assert not re.search('navigator\\.|WebSocket|fetch\\(|XMLHttpRequest|<script src|https?://',html)
    assert read(D/'decode.js').strip() in html
    assert all(sha(P/k)==v for k,v in data('rebuild.json')['application_sha256'].items())
    src=data('engineering.json')['board_assets']
    assert all(sha(P/'work/source_audit'/f'skudoc_{i}.webp')==row['sha256']for i,row in zip([0,4,5,8],src))
    assert not any(any(D.rglob('*.'+s))for s in ('bin','exe','hex','elf','zip','rar'))
    stats.update(official_files=23,client_sources=22,complete_can_id_scan=2048,ambiguous_versions=256,decoder_checks=3662,live_hardware=False,original_inputs_unchanged=True,patch_sha256=info['patch_sha256'])
    (D/'delivery.json').write_text(json.dumps(stats,indent=2)+'\n','utf8')
    with (D/'核对表.csv').open('w',encoding='utf-8-sig',newline='')as out:
        w=csv.writer(out);w.writerow(['评审文件','字节','SHA256'])
        for f in sorted(D.rglob('*')):
            if not f.is_file() or '__pycache__' in f.parts or f==D/'核对表.csv':continue
            w.writerow([f.relative_to(D).as_posix(),f.stat().st_size,sha(f)])
    print('PASS',stats)
if __name__=='__main__':main()
