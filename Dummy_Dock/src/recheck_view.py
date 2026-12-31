from source import *
from playwright.sync_api import sync_playwright
import json, sys
root=OUT
a=json.loads((WORK/'auditA.json').read_text(encoding='utf8'))
with sync_playwright() as ps:
    b=ps.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--enable-unsafe-swiftshader','--use-angle=swiftshader','--no-first-run'])
    page=b.new_page(viewport={'width':1500,'height':962})
    errors=[]
    page.on('pageerror',lambda er:errors.append(str(er)[:220]))
    page.on('request',lambda r:errors.append(r.url[:64]) if r.url.startswith('http') else None)
    page.set_content('''<!doctype html><meta charset="utf-8"><style>
    body{margin:0;background:#fff;color:#112e36;font-family:"Microsoft YaHei",sans-serif;padding:30px 38px}
    .top{font:600 19px Consolas;letter-spacing:2.2px;color:#0c7368;display:flex;justify-content:space-between;align-items:center;border-bottom:2px solid #24525b;padding:0 0 12px}
    .top span{font:600 18px Microsoft YaHei;color:#944125;letter-spacing:.6px}
    h1{font-size:37px;margin:16px 0 19px;letter-spacing:-1px}main{display:grid;grid-template-columns:430px 974px;gap:20px}
    .overall{height:692px;position:relative;background:#f4f6f5;overflow:hidden}
    .overall img{width:100%;height:100%;object-fit:contain}
    .heading{position:absolute;top:19px;left:23px;font-weight:700;font-size:23px;letter-spacing:.5px}
    svg{width:100%;height:692px;display:block}text{font:600 26px "Microsoft YaHei";fill:#1c343e}
    .orange{fill:#a03c18}.cap{font-size:23px;color:#395158;margin-top:16px;line-height:1.5}
    .cap b{color:#b0431a}path{fill:none;stroke:#203940;stroke-width:2.35}
    .pt{fill:white;stroke:#213d46;stroke-width:2.6}.sub{font-weight:400;font-size:21.5px}
    </style><div class="top">DUMMY DOCK　/　D1　　A<span>结构评审　·　未完成固定与承重验证</span></div>
    <h1>肘托装配状态　<span style="color:#517473;font-size:25px;font-weight:400">拆分 0%　/　17 件</span></h1>
    <main><div><div class="overall"><img src="A.png"><div class="heading">支座总装</div></div>
    <div class="cap">斜面座、绿色调高块与立柱贴合。<br>四颗 M4 和两颗 M5 均对孔。</div></div>
    <div><svg viewBox="0 0 1140 810">
      <image href="A_close.png" x="0" y="0" width="1140" height="810"/>
      <text x="26" y="48">顶部局部放大</text>
      <path d="M458 279 L304 170 H42"/><circle class="pt" cx="458" cy="279" r="6"/>
      <text x="43" y="154">两侧金色方块 · 承力垫</text>
      <path d="M555 335 L611 112 H1084"/><circle class="pt" cx="555" cy="335" r="6"/>
      <text x="631" y="95">软触头 · 压在薄膜感应区上</text>
      <text class="sub" x="631" y="150">受压时与硬垫齐平，预压量待定</text>
      <path d="M733 444 L883 311 H1114"/><circle class="pt" cx="733" cy="444" r="6"/>
      <text x="888" y="292">光学检测板</text>
      <text class="sub" x="905" y="350">黑白片装在大臂</text>
      <path d="M480 452 L217 360 H35"/><circle class="pt" cx="480" cy="452" r="6"/>
      <text class="orange" x="35" y="341">薄膜压力传感器</text>
      <path d="M380 553 L197 676 H38"/><circle class="pt" cx="380" cy="553" r="6"/>
      <text class="orange" x="38" y="719">引尾伸出约 19 mm</text>
      <text class="sub" x="38" y="755">缺少固定与走线保护</text>
    </svg>
    <div class="cap"><b>仍未解决</b>　传感器板和软触头缺少可靠固定，触头能否稳定触发还需验证。<br>单独显示肘托时，随大臂运动的黑白标记已隐藏。</div></div></main>'''.replace('<meta charset="utf-8">','<meta charset="utf-8"><base href="'+WORK.as_uri()+'/">'))
    # open generated plate as a file to permit local-only graphical resources
    sheet=WORK/'A-check.html';sheet.write_text(page.content(),encoding='utf8')
    page.goto(sheet.as_uri(),wait_until='load')
    page.evaluate('document.fonts.ready')
    assert page.evaluate('document.images[0].naturalWidth')==800
    page.screenshot(path=str(OUT/'D1-A-assembly.png'),full_page=True)
    print('diagram created',flush=True)
    page.close()
    page=b.new_page(viewport={'width':1312,'height':900})
    page.on('pageerror',lambda er:errors.append(str(er)[:220]))
    page.goto((OUT/'Dummy-Dock-D1.html').as_uri()+'?mode=1',wait_until='domcontentloaded',timeout=50000)
    page.wait_for_function("window.DONE===true",timeout=45000)
    vals=lambda:page.evaluate("window.inspectDock()")
    v=vals()
    print('A visible:',len(v))
    assert sorted(d[0] for d in v)==sorted(a['stepA'])
    assert all(all(t==0 for t in d[1:]) for d in v)
    page.screenshot(path=str(WORK/'check-alone.png'))
    page.locator('#showarm').click()
    assert [r for r in vals() if r[0].startswith('C05')]==[['C05_1_Datum',0,0,0],['C05_2_Datum',0,0,0]]
    page.locator('#explode').fill('65')
    v=vals()
    assert len(v)==17 and not any(r[0].startswith('C05') for r in v)
    assert '65%' in page.locator('#stamp').inner_text()
    print('exploded mode 17 parts')
    page.locator('#showarm').click()
    assert page.locator('#explode').input_value()=='0'
    page.locator('#tabs button').first.click()
    page.locator('#showarm').click()
    assert not any(r[0].startswith('C05') for r in vals())
    print('C05 hidden with arm, 65% label and 0% reset verified. Browser errors:',errors)
    assert not errors
    b.close()
