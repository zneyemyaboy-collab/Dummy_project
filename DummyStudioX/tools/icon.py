"""把自绘 SVG 标志渲染成 Windows 多尺寸图标。"""
from pathlib import Path
import struct
from playwright.sync_api import sync_playwright

def render():
    root=Path(__file__).resolve().parent
    svg=(root.parent/"web/src/logo.svg").read_text(encoding="utf8")
    blobs=[]
    with sync_playwright() as p:
        browser=p.chromium.launch(channel="chrome",headless=True)
        page=browser.new_page(viewport={"width":256,"height":256})
        for n in [16,24,32,48,64,128,256]:
            page.set_content(f"<style>body{{margin:0}}svg{{width:{n}px;height:{n}px}}</style>"+svg)
            blobs.append((n,page.locator('svg').screenshot(omit_background=True)))
        browser.close()
    head=bytearray(struct.pack("<HHH",0,1,len(blobs)))
    place=6+16*len(blobs)
    for n,blob in blobs:
        head.extend(struct.pack("<BBBBHHII",n%256,n%256,0,0,1,32,len(blob),place))
        place+=len(blob)
    (root/"studio.ico").write_bytes(bytes(head)+b"".join(b for n,b in blobs))

if __name__=="__main__":
    render()
