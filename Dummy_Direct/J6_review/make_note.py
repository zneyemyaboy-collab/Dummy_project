from pathlib import Path
import fitz, json
from playwright.sync_api import sync_playwright
out=Path(__file__).resolve().parent
p=next(out.parents[1].glob('1.Dummy*/*/6.Docs/Pins*.pdf'))
q=fitz.open(p)
q[2].get_pixmap(matrix=fitz.Matrix(3.5,3.5),clip=fitz.Rect(72,106,515,365),alpha=False).save(str(out/'Motor35-ports.png'))
a=json.loads((out/'audit.json').read_text('utf8'))
assert a['TIM4_update_Hz']==20000 and a['p3'][5]=='UART1_RX'
with sync_playwright() as ps:
    b=ps.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--no-first-run'])
    pg=b.new_page(viewport={'width':1180,'height':860})
    pg.goto((out/'J6-plan.html').as_uri(),wait_until='load')
    pg.emulate_media(media='print')
    pg.evaluate('document.fonts.ready')
    g=pg.evaluate("""Array.from(document.querySelectorAll('section')).map(s=>s.querySelector('footer').getBoundingClientRect().top-Math.max(...Array.from(s.querySelectorAll('main *')).map(i=>i.getBoundingClientRect().bottom)))""")
    print('footer gaps',g)
    pg.pdf(path=str(out/'J6-plan.pdf'),print_background=True,prefer_css_page_size=True)
    b.close()
r=fitz.open(out/'J6-plan.pdf')
print('pages',len(r))
for i,page in enumerate(r):
    page.get_pixmap(matrix=fitz.Matrix(1.23,1.23),alpha=False).save(str(out/f'J6-plan-{i+1}.png'))
assert len(r)==2 and min(g)>4
