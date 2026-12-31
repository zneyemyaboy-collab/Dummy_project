from source import *
from playwright.sync_api import sync_playwright
import sys
shows=[
 ('overall',0,[.57,-1.25,.47],[15,-3,107],316,False,0,False,1620,1100),
 ('A',1,[.80,-1.5,.65],[-108,-20,57],199,True,0,False,800,1220),
 ('A_cut',1,[.48,-1.1,.83],[-110,-21,121],55,True,0,False,1200,780),
 ('A_exp',1,[.78,-1.5,.80],[-108,-20,82],267,True,65,False,810,1300),
 ('A_close',1,[.50,-1.12,.96],[-107,-23,121],67,True,0,False,1140,810),
 ('A_rail',1,[.51,-1.45,.28],[-108,-20,122],64,False,0,True,1140,810),
 ('B',2,[.72,1.4,1.03],[4,11,147],48,True,0,False,1040,810),
 ('B_exp',2,[1.2,1.38,.9],[3,17,151],60,True,48,False,1100,860),
 ('B_in',2,[.6,1,.4],[3,11,147],65,False,0,True,1090,820),
 ('C',3,[.55,-1.20,.62],[-15,-5,152],206,False,0,True,1430,880),
 ('stop',4,[-.26,1.4,.17],[-6,18.75,95],37,False,0,False,1100,720),
 ('side',0,[0,-1,.0],[17,-3,108],302,False,0,False,1580,1050)
]
def render():
    with sync_playwright() as p:
        b=p.chromium.launch(executable_path=r'C:\Program Files\Google\Chrome\Application\chrome.exe',headless=True,args=['--disable-background-networking','--enable-unsafe-swiftshader','--use-angle=swiftshader','--no-first-run'])
        page=b.new_page(viewport={'width':1400,'height':900})
        page.on('pageerror',lambda e:print('err',str(e)[:240]))
        page.goto((OUT/'Dummy-Dock-D1.html').as_uri()+'?shot',wait_until='domcontentloaded',timeout=60000)
        page.wait_for_function("!!window.DONE",timeout=50000)
        for s in shows:
            if len(sys.argv)>1 and s[0] not in sys.argv[1:]:continue
            name,mode,dir,c,size,hide,explode,ghost,w,h=s
            page.set_viewport_size({'width':w,'height':h})
            page.evaluate('(arg)=>window.preview(...arg)',[mode,dir,c,size,hide,explode,ghost])
            page.wait_for_function("!!window.DONE",timeout=35000)
            path=OUT/'D1-overview.png' if name=='overall' else WORK/(name+'.png')
            page.screenshot(path=str(path),timeout=40000)
            print('done',name,path.stat().st_size,flush=True)
        b.close()
if __name__=='__main__':render()
