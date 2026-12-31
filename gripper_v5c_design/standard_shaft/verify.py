"""Generate a revision-specific assembly schedule, collect dimensional checks, verify the offline file set."""
from pathlib import Path
import io,csv,hashlib,json,struct,base64,gzip,re,fitz
from PIL import Image
here=Path(__file__).resolve().parent
r=here.parent;d=here/'output';w=r/'work/standard_shaft'
def load(n):return json.loads((w/f'{n}.json').read_text('utf8'))
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def schedule():
    with (r/'output/B-CAN-装配清单.csv').open(encoding='utf-8-sig',newline='')as f:prior=list(csv.reader(f))
    new=[['版本状态']+prior[0]]
    for row in prior[1:]:
        group,k,name,n,material,note,ref=row
        if ref:ref='../../output/'+ref
        status='沿用，实物待核'
        if k=='B02':name='28D 尾盖参考外廓';note='两侧分别预留供电、CAN，另侧留绕组出口。测量实物前不下料。含线环与插头总高未知。';ref='B-Stock-33.step';status='占位，暂不加工'
        if k=='B05':note='原模数 0.6、20 齿。相对原版绕 Y 翻面 180°，齿面朝电机，轮毂朝轴尖。紧定中心距安装面 12.07。';status='翻转安装'
        if k=='B07':name='双轨横梁';note='108×32.56×3.5，中心 Ø6.50 通孔，六个轨道孔 X=±14/±29/±44。两端另设偏置挡销。';ref='parts/B07-Dual.step';status='新版试配'
        if k=='B08':name='加长连接部齿条';note='装两件，左侧按 Z 轴互转 180°。工作齿面移向电机 4.23。复核根部圆角、背隙和连接部抗弯。';ref='parts/B08-Dual-R.step';status='新版试配'
        if k=='B09':name='双轨滑座';note='装两件，左侧按 Z 轴互转 180°。闭合滑块中心距腕轴 12.50，两个滑块安装孔沿横轨方向相隔 8。';ref='parts/B09-Dual-R.step';status='新版试配'
        if k=='BC':name='28 级标准长轴步进电机';material='随成品套件';note='优先随 BD 购买。外形按 30.50 机身、20.50 轴伸、D 轴 Ø5 建模。23×23 前孔距与 Ø22 止口须实测。';status='勿重复买'
        if k=='BD':name='MKS SERVO28D CAN 电机套餐';material='一块 CAN 成品板';note='选套餐四 CAN MT。需核对 0x31、0x38 和 0x98，不用 RS485。电机、磁铁随套件的项目不重复买。';ref='../README.md';status='询价，待实物核定'
        if k=='BM':status='勿重复买';note='随套件确认磁铁、径向极性、同轴度与间隙。不按示意固定磁编距离。'
        if k=='BR':name='MGN5 同尺寸短轨';n='2';note='每根长 50、宽 5、高 3.6，端距 10，孔距 15，共 3 孔。必须先核商家图。';material='配套导轨';status='替换原整轨';ref='fit-stl/Rail-Spacing-Test.stl'
        if k=='BL':name='MGN5C 短滑块';note='每轨 1 个。长 16、宽 12、轨块总高 6，跨轨方向两螺孔，中心距 8，M2 深度 1.5。19 长版本不合适。';status='成套买，核孔向'
        if k=='BS3':name='M2.5×6 沉头螺钉';note='试配按前板厚 3.35、名义旋入 2.65。核螺纹、头高及实际有效啮合。';status='试排缩短 1 mm'
        if k=='BS5':n='6';note='每轨三颗，中间不装螺钉。按实物沉孔选择头部高度，注意不能顶穿横梁。';status='数量调整'
        if k=='BP':note='两侧销中心位置在局部坐标 ±(52.30, -8.10)，防脱方式须实测。名义全开距滑座 0.22，实际试装先限 64。';status='换位置'
        if k=='BS1':note='电机机身按 30.50。现有长螺钉仅作包络，实机板与绕组、贯穿孔结构、压紧位置和牙深待测。';status='待实物定长'
        if k=='BG':note='D 面应覆盖安装面起 11.06 至 13.08 mm 的模拟螺钉包络，并留工艺余量。需要配对确认压紧与防松。'
        if k=='K01':note='按上置 44° 核对。现有 400×240 内参仅作投影基准，图传排线未建模。'
        if k=='L':note='采用原 zRed v1.3 接线核查，1/2 正、3 L、4 H、5/6 地。实物断电核对后再判定取电路径，禁六芯直插。'
        new.append([status,group,k,name,n,material,note,ref])
    for row in new[1:]:
        assert not row[-1]or(d/row[-1]).exists(),row
    assert {row[2]:row[4]for row in new[1:]if row[2]in ('BR','BL','BS5','B07','B08','B09')}=={'BR':'2','BL':'2','BS5':'6','B07':'1','B08':'2','B09':'2'}
    with (d/'双短轨-试配清单.csv').open('w',encoding='utf-8-sig',newline='')as f:csv.writer(f).writerows(new)
def verify():
    a={n:load(n)for n in ['assemblies','clearance','camera','tail_check','parts','app','whole']}
    a['single']=json.loads((d/'single-rail/checks.json').read_text('utf8'))
    a['tooth_check']=json.loads((d/'mesh.json').read_text('utf8'))
    assert a['tooth_check']['mesh_steps']==3301 and a['tooth_check']['min_2_to_64_mm']==1.5
    assert all(item['passed'] for item in a['assemblies'])and len(a['assemblies'])==4
    assert a['single']['step_33']['passed'] and a['single']['effective_length']==154.55
    assert a['whole']['instances_original']==180 and a['whole']['instances_added']==157
    assert sha(d/'Dummy-V2-B-Stock-Top.step')==a['whole']['sha256']
    assert not any(x['intersections']for x in a['whole']['jaw_checks'].values())
    assert all(not x['hits'] for x in a['clearance']['sweep'].values())
    assert len(a['clearance']['tolerance_samples'])==9
    assert len(a['camera']['blocked'])==9 and all(t[1]==0 for t in a['camera']['blocked'])
    assert a['app']['mode']=='webgl' and a['app']['static']and a['app']['mobile'] and not a['app']['errors'] and not a['app']['external_requests']
    with fitz.open(d/'B-标准轴试配说明.pdf')as pdf:
        assert len(pdf)==5 and len(pdf[-1].get_links())==4
        assert '147.75' in pdf[0].get_text()and '154.55'in pdf[3].get_text()
    v=(d/'B-标准轴双导轨-3D.html').read_text('utf8')
    j=json.loads(v.split('<script id="cad" type="application/json">')[1].split('</script>')[0])
    assert {k:len(json.loads(gzip.decompress(base64.b64decode(x))))for k,x in j['mesh'].items()}=={'arm':180,'B':99,'KB':58}
    for n,x in j['mesh'].items():assert base64.b64decode(x)==(w/f'mesh{n}.json.gz').read_bytes()
    for tag in ['views','fit-stl','parts']:
        assert (d/tag).exists()
    for q in d.rglob('*.png'):
        with Image.open(q)as im:im.verify()
    for q in d.rglob('*.step'):
        with q.open('rb')as f:
            assert b'ISO-10303-21'in f.read(55)
            f.seek(-120,2);assert b'END-ISO-10303-21'in f.read()
    for q in d.rglob('*.stl'):
        b=q.read_bytes()
        assert len(b)==84+50*struct.unpack_from('<I',b,80)[0]
    a['scope']='unpowered fit review only. Not approved for commerce, powered motion, load or manufacturing.'
    (d/'checks.json').write_text(json.dumps(a,indent=2,ensure_ascii=False),'utf8')
    with (d/'核对表.csv').open('w',encoding='utf-8-sig',newline='')as f:
        out=csv.writer(f);out.writerow(['文件','字节','SHA256'])
        paths=[x for x in sorted(d.rglob('*')) if x.is_file() and x.name!='核对表.csv']
        for q in paths:out.writerow([q.relative_to(d).as_posix(),q.stat().st_size,sha(q)])
    for doc in [here/'README.md',r/'README.md']:
        for link in re.findall(r'\]\(([^)]*)\)',doc.read_text('utf8')):
            if not link.startswith('http'):assert (doc.parent/link).exists(),link
    print('Verified',len(paths),'output files,',sum(q.stat().st_size for q in paths),'bytes')
if __name__=='__main__':schedule();verify()
