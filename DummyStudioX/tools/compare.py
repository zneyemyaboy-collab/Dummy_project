"""把两次同机位运行截图嵌入本地对照页。图片原样显示，不做修图。"""
from pathlib import Path
import base64

ROOT=Path(__file__).resolve().parents[1]
def uri(path):
    return "data:image/png;base64,"+base64.b64encode(path.read_bytes()).decode("ascii")
PAGE="""<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Dummy Studio X · 模型对照</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f4f6f8;color:#202936;font:14px/1.6 "Segoe UI","Microsoft YaHei UI",sans-serif}
main{max-width:1280px;margin:0 auto;padding:26px 4vw 22px}
header,footer,nav{display:flex;gap:12px;align-items:center;justify-content:space-between;flex-wrap:wrap}
header{margin:0 0 16px}h1{font-size:22px;letter-spacing:-.4px;margin:0}h1 b{color:#e7442c}
nav{gap:5px}button{cursor:pointer;background:white;border:1px solid #d8dde3;font:inherit;color:#444f61;border-radius:8px;padding:5px 14px}
button[aria-pressed=true]{background:#273444;color:white;border-color:transparent}
figure{--pc:46%;position:relative;aspect-ratio:1087/679;margin:0;overflow:hidden;border-radius:14px;background:#eef1f4;box-shadow:0 0 0 1px #20334312,0 10px 35px #17253f0a;isolation:isolate;cursor:ew-resize;user-select:none;touch-action:none}
figure>div{position:absolute;inset:0;overflow:hidden}
img{position:absolute;width:132.4747%;max-width:none;height:auto;top:-9.7202%;left:0;pointer-events:none;transform:translate(var(--ox,0),var(--oy,0)) scale(var(--zoom,1));transform-origin:0 0}
.old{clip-path:inset(0 calc(100% - var(--pc)) 0 0)}
.handle{position:absolute;left:var(--pc);width:2px;top:0;bottom:0;background:#fff;filter:drop-shadow(0 0 2px #19212b80)}
.handle:after{content:"‹  ›";position:absolute;top:48%;left:1px;transform:translate(-50%,-50%);background:#fff;color:#344457;font:bold 23px/38px Arial;width:38px;height:38px;text-align:center;border-radius:50%}
.tag{position:absolute;bottom:47px;left:15px;background:#202935df;color:white;font-size:13px;border-radius:6px;padding:4px 11px}
.tag.after{right:15px;left:auto;background:#cf3f29}
footer{margin-top:15px;color:#586475;font-size:13px}p{margin:0}input{accent-color:#e7452b;cursor:pointer;display:block;width:100%;margin:18px 0 4px}
@media(max-width:660px){main{padding:14px}h1{font-size:18px}footer{gap:6px}button{font-size:12px;padding:4px 8px}.tag{font-size:10px;padding:3px 5px;bottom:6px}.handle:after{width:24px;height:24px;font-size:15px;line-height:24px}}
</style></head>
<body><main>
<header><h1>Dummy Studio <b>X</b>　模型对照</h1>
<nav><button aria-pressed="true" data-view="1,0,0">整机</button><button data-view="2.45,202,113">肩部与连杆</button><button data-view="2.08,402,108">腕部与夹爪</button><button data-view="2.52,225,330">底座</button></nav></header>
<figure id="panel"><div><img src="__NEW__" alt="高清版"></div><div class="old"><img src="__OLD__" alt="原版"></div><i class="handle"></i><span class="tag">调整前</span><span class="tag after">高清版</span></figure>
<input type="range" aria-label="左右比较" min="0" max="1000" value="460">
<footer><p>拖动分隔线，用同一机位对照两次实际渲染。</p><p>Dummy V2B　·　原始装配体重新细分　·　曲面法线与接触阴影</p></footer>
</main>
<script>
const panel=document.querySelector('figure'),range=document.querySelector('input');
function slide(value){range.value=value;panel.style.setProperty('--pc',range.value/10+'%')}
function move(e){const r=panel.getBoundingClientRect();slide(1000*(e.clientX-r.left)/r.width)}
panel.onpointerdown=e=>{panel.setPointerCapture(e.pointerId);move(e)};
panel.onpointermove=e=>{if(panel.hasPointerCapture(e.pointerId))move(e)};
range.oninput=()=>slide(range.value);
for(const btn of document.querySelectorAll('button'))btn.onclick=()=>{
  for(const other of document.querySelectorAll('button'))other.setAttribute('aria-pressed',String(btn===other));
  const [s,x,y]=btn.dataset.view.split(',').map(Number);
  panel.style.setProperty('--zoom',s);
  panel.style.setProperty('--ox',-x*s/14.4+'%');
  panel.style.setProperty('--oy',-(y*s+66*(s-1))/9+'%');
  slide(500)
}
</script></body></html>"""
if __name__=="__main__":
    page=PAGE.replace("__OLD__",uri(ROOT/"build/base-render.png")).replace("__NEW__",uri(ROOT/"review/work/hd-main.png"))
    (ROOT/"review/模型对照.html").write_text(page,encoding="utf-8")
