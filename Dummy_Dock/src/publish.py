from paper import *
from pathlib import Path
def template():
    # True-size SVG, no scaling, printed separately from the review.
    t=['''<!doctype html><html lang="zh-CN"><meta charset=utf-8><title>Dummy Dock D1 空台定位</title>
    <style>@page{size:297mm 210mm;margin:0}body{margin:0}svg{display:block;width:297mm;height:210mm;print-color-adjust:exact;-webkit-print-color-adjust:exact}
    text{font:3.6px 'Microsoft YaHei';fill:#1a3037}.sm{font:3.1px 'Microsoft YaHei';fill:#486265}.big{font-size:6px;font-weight:700}.strong{font-size:4.2px;font-weight:700}.accent{fill:#00776c}.alert{fill:#a13f18}path,rect,circle,line{stroke:#1b3337;stroke-width:.32;fill:none}.dim{stroke:#526e74;stroke-width:.25;fill:none}
    .dash{stroke:#6c7f80;stroke-dasharray:2 1;stroke-width:.26}.a{stroke:#05766b;fill:#edf6f2;stroke-width:.44}.fill{fill:#f2f4f3}</style>
    <svg viewBox="0 0 297 210" xmlns="http://www.w3.org/2000/svg">
    <text x="12" y="15" class="big">Dummy Dock  D1　/　肘托 A 空台定位纸</text><text x="284" y="14" class="strong accent" text-anchor="end">A4 横向　1∶1　单位 mm</text>
    <path d="M12 20H285"/><text x="12" y="27" class="alert">仅用来核对占地和开关空间。选择“实际大小 / 100%”打印，先量校验线。禁止据此钻孔或对通电设备试放。</text>
    <text x="12" y="34" class="sm">俯视方向。底座回转中心为原点，夹爪方向为 +X。底脚中心在 (−108，−20)。台面紧固、走线与防脱形式待现场确认。</text>
    <g transform="translate(191 106) scale(1 -1)">
    <rect x="-50" y="-50" width="100" height="100" rx="9" class="fill"/>
    <rect x="-62.55" y="2.32" width="12.55" height="19" rx="1" class="dash"/>
    <rect x="-61" y="-25.4" width="11" height="50.8" class="dash"/>
    <circle cx="0" cy="0" r="32.5" class="dash"/>
    <rect x="-140" y="-48" width="64" height="56" rx="5" class="a"/>
    <rect x="-125" y="-34.5" width="34" height="29" rx="2" class="dash"/>
    <rect x="-130" y="-35" width="44" height="30" class="dash"/>
    <path d="M-149 0 H65 M0 -56V56 M-108 -57V20 M-150 -20H-69" class="dash"/>
    <circle cx="0" cy="0" r="1.2"/><path d="M-4 0h8M0 -4v8M-111 -20h6M-108 -23v6"/>
    <path d="M55 0H73l-4 2M73 0l-4 -2M0 52v8l-1.5 -3M0 60l1.5 -3"/>
    ''']
    for x in [-41,41]:
        for y in [-41,41]:t.append(f'<circle cx="{x}" cy="{y}" r="2.75" class="dash"/>')
    for x in [-133,-83]:
        for y in [-36,-4]:
            t.append(f'<rect x="{x-2.75}" y="{y-7}" width="5.5" height="14" rx="2.75"/><path class="dim" d="M{x-3.8} {y}h7.6M{x} {y-8}v16"/>')
    for x in [-118,-98]:t.append(f'<circle cx="{x}" cy="-20" r="2.75" class="dash"/>')
    t.append('''<path d="M-140 12v19 M-76 12v19 M-140 28H-76 M-141 27l2 2 M-77 27l2 2 M-145 8h-13 M-145 -48h-13 M-155 8v-56 M-156 7l2 2 M-156 -49l2 2 M-108 -52v-13 M0 -52v-13 M-108 -62H0 M-109 -63l2 2 M-1 -63l2 2" class="dim"/>
    <path d="M-145 -20h-24v20h19 M-170 1l2 -2 M-170 -19l2 -2" class="dim"/>
    </g>
    <text x="83" y="75.5" class="strong" text-anchor="middle">64</text><text x="32" y="126" transform="rotate(-90 32 126)" class="strong" text-anchor="middle">56</text>
    <text x="19" y="116" transform="rotate(-90 19 116)" class="strong" text-anchor="middle">20</text>
    <text x="136" y="166" class="strong" text-anchor="middle">108</text>
    <text x="83" y="60" class="strong accent" text-anchor="middle">支座 A 底脚轮廓</text>
    <text x="83" y="67" class="sm" text-anchor="middle">4 个竖槽　14 × 5.5　中心距 50 × 32</text>
    <text x="83" y="116" text-anchor="middle" class="sm">上座投影</text><text x="83" y="136" text-anchor="middle" class="sm">立柱投影</text>
    <text x="191" y="85" class="strong" text-anchor="middle">原底座投影</text><text x="191" y="92" text-anchor="middle">100 × 100</text>
    <text x="191" y="119" text-anchor="middle" class="strong">J1 轴线</text>
    <text x="191" y="134" class="sm" text-anchor="middle">虚线孔仅示意原模型</text>
    <text x="266" y="107" class="strong">+X</text><text x="195" y="48" class="strong">+Y</text>
    <text x="262" y="114" class="sm" text-anchor="middle">夹爪方向</text>
    <path d="M134 97L126 84H109" class="dim"/><text x="110" y="81" class="sm">开关区</text>
    <path d="M12 177H285"/><text x="12" y="185" class="strong">打印比例校验</text>
    <path d="M13 193H113M13 190v6M113 190v6" style="stroke-width:.45"/><text x="63" y="191" text-anchor="middle">100.00 mm</text>
    <text x="132" y="185">空台检查　□ 底脚完整落座　□ 无线缆阻挡　□ 开关仍可触及</text>
    <text x="132" y="193" class="sm">校验线实测 _______ mm　　底座下方有无增高件 ____________</text>
    </svg></html>''')
    return ''.join(t)
def make(which='both'):
    jobs=[('D1-design',report()),('D1-footprint-1to1',template())]
    with sync_playwright() as pl:
        b=pl.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--no-first-run'])
        for name,source in jobs:
            if which!='both' and name!=which:continue
            htmlpath=WORK/(name+'.html');path=OUT/(name+'.pdf')
            htmlpath.write_text(source,encoding='utf8')
            page=b.new_page(viewport={'width':1140,'height':805})
            page.goto(htmlpath.absolute().as_uri(),wait_until='load')
            page.emulate_media(media='print');page.evaluate("document.fonts.ready")
            print('images',page.evaluate("Array.from(document.images).map(x=>x.naturalWidth)"))
            errs=page.evaluate("""Array.from(document.querySelectorAll("section")).map(s=>{
            let f=s.querySelector('footer').getBoundingClientRect().top,b=Math.max(...Array.from(s.querySelectorAll('main p, main td, main img,main figcaption,main figure,main h3')).map(e=>e.getBoundingClientRect().bottom))
            return (f-b).toFixed(1)})""")
            print(name,'bottom space px:',errs)
            page.pdf(path=str(path),prefer_css_page_size=True,print_background=True,margin={'top':'0','bottom':'0','left':'0','right':'0'})
            page.close()
            doc=fitz.open(path)
            print('count',len(doc),'mm',doc[0].rect.width/72*25.4,doc[0].rect.height/72*25.4)
            for i,pg in enumerate(doc):
                pg.get_pixmap(matrix=fitz.Matrix(1.16,1.16),alpha=False).save(str(WORK/(name+'_%d.png'%(i+1))))
            if name.endswith('1to1'):
                lines=[abs(k[1].x-k[2].x)*25.4/72 for q in doc[0].get_drawings() for k in q['items'] if k[0]=='l']
                print('graphical 100mm',min(lines,key=lambda x:abs(x-100)))
                assert abs(min(lines,key=lambda x:abs(x-100))-100)<.05
            doc.close()
        b.close()
if __name__=='__main__':make(sys.argv[1] if len(sys.argv)>1 else 'both')
