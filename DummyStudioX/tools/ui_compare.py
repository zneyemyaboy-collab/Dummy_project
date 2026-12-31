"""以相同 WebView2 内容区尺寸的两张未修改截图制作离线对照。"""
from pathlib import Path
from base64 import b64encode

BASE=Path(__file__).resolve().parents[1]
PAGE="""<!doctype html>
<html lang="zh-CN">
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Dummy Studio X · 界面对照</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0d141d;color:#deebfc;font:14px/1.5 "Segoe UI","Microsoft YaHei UI",sans-serif;}
main{max-width:1590px;margin:auto;padding:22px clamp(12px,3vw,36px) 26px}
header,nav,footer,.brand{display:flex;align-items:center;justify-content:space-between;gap:12px}
header{margin:0 0 17px;flex-wrap:wrap}
.brand{font-size:19px;letter-spacing:-.03em;font-weight:720;gap:10px}
.brand img{width:35px;height:35px}.brand i{color:#40b9ff}.brand em{padding-left:14px;border-left:1px solid #3d4d61;
font:500 14px "Microsoft YaHei UI",sans-serif;color:#acc0d8}
nav{gap:2px;border:1px solid #293a4d;background:#101a26;border-radius:9px;padding:3px}
button,a{border:0;outline:0;background:transparent;color:#aebdd0;font:inherit;cursor:pointer}
button{padding:6px 15px;border-radius:6px;font-size:13px}
button:hover,a:hover{color:white}
button[aria-pressed=true]{background:#18334b;color:#59c8ff;box-shadow:inset 0 0 0 1px #285376}
button:focus-visible,a:focus-visible{outline:2px solid #59c8ff}
figure{display:block;aspect-ratio:1503/942;position:relative;margin:0;border-radius:9px;overflow:hidden;
cursor:ew-resize;touch-action:none;box-shadow:0 0 0 1px #324156,0 16px 80px #03091555;--cut:36%;user-select:none}
figure img{display:block;width:100%;height:100%;pointer-events:none;position:absolute;inset:0}
#old{clip-path:inset(0 calc(100% - var(--cut)) 0 0)}
.hair{pointer-events:none;position:absolute;inset:0 auto 0 var(--cut);height:100%;width:2px;background:#68daff;
filter:drop-shadow(0 1px 4px #061124a8)}
.hair b{display:grid;place-items:center;position:absolute;top:50%;left:1px;transform:translate(-50%,-50%);
border-radius:50%;width:38px;height:38px;background:#071827;color:white;border:2px solid #68daff;letter-spacing:1px;font:bold 19px "Segoe UI",sans-serif}
figure.end .hair{display:none}
input{width:100%;display:block;accent-color:#42c0ff;margin:17px 0 8px;cursor:ew-resize}
footer{color:#93a8c2;font-size:12px;line-height:1.8;flex-wrap:wrap;gap:4px}
footer a{color:#53c3ff;text-decoration:none}
@media(max-width:670px){header{gap:9px}.brand{font-size:17px}button{font-size:12px;padding:5px 9px}.hair b{width:24px;height:24px;font-size:14px}}
</style>
<main>
<header><div class="brand"><img src="__ICON__" alt=""><span>Dummy Studio <i>X</i></span><em>操作界面对照</em></div>
<nav><button data-value="1000">原界面</button><button data-value="360" aria-pressed="true">拖动对照</button><button data-value="0">新版</button></nav></header>
<figure id="compare"><img src="__AFTER__" alt="新版窗口"><img id="old" src="__BEFORE__" alt="改版前窗口"><div class="hair"><b>‹ ›</b></div></figure>
<input type="range" id="pct" min="0" max="1000" value="360" aria-label="左右对照">
<footer><span>左侧为改版前，右侧为当前桌面窗口。拖动分隔线或按方向键调整。</span>
<a href="工作台操作演示.mp4">观看操作演示 ↗</a></footer>
</main>
<script>
const frame=document.getElementById('compare'),pct=document.getElementById('pct');
const buttons=document.querySelectorAll('nav button');
function set(value){
  pct.value=value;const pos=Number(pct.value);
  frame.style.setProperty('--cut',pos/10+'%');frame.classList.toggle('end',pos===1000||pos===0);
  buttons.forEach(b=>b.setAttribute('aria-pressed',String(b.dataset.value===String(pos===0||pos===1000?pos:360))))
}
function drag(event){const r=frame.getBoundingClientRect();set((event.clientX-r.left)/r.width*1000)}
frame.onpointerdown=e=>{frame.setPointerCapture(e.pointerId);drag(e)};
frame.onpointermove=e=>{if(frame.hasPointerCapture(e.pointerId))drag(e)};
pct.oninput=()=>set(pct.value);
for(const b of buttons)b.onclick=()=>set(b.dataset.value);
set(360)
</script></html>"""
def embed(p,typ="png"):
    return "data:image/"+typ+";base64,"+b64encode((BASE/p).read_bytes()).decode("ascii")
if __name__=="__main__":
    content=PAGE.replace("__ICON__",embed("web/src/logo.svg","svg+xml")).replace("__AFTER__",embed("build/desktop-console.png")).replace("__BEFORE__",embed("build/ui-prepolish-v1_1/window.png"))
    (BASE/"review/界面对照.html").write_text(content,encoding="utf-8")
