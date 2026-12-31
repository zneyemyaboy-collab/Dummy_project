const $=id=>document.getElementById(id), P=new URLSearchParams(location.search);
const shot=P.has('shot');if(shot)document.body.classList.add('shot');
let tab=0, controls=false, arm=true, spin=0, elev=0, zoom=1, span=420, center=[0,0,0], onScreen=[], actors=[], pins=[], canvas=$('view'), cam,renderer,scene, ground,grid,T,requested=false;
const specs=[
  ['00 / DUMMY-B V2','停靠时承重，<br>上电时验位','后肘由固定支座 A 承托，折叠挡块 B 限制小臂继续合拢。光学标记与三块倾角板用于判断各段是否停在已知姿态。',[['名义 J2 / J3','−74° / 179°'],['原限位内余量','每轴 1°'],['新增模型','32 个实体'],['适用范围','空爪、静态停靠']],'先从原机止挡与零点复测入手，再决定肘托高度。挡块 B 为可选项，需单独确认 J3 的实际下垂与安装空间。','本设计只在停靠位置承重。悬空时断电，仍需独立制动与防坠。','总装 STEP','D1-on-Dummy-B.step',[13,-3,104],[.6,-1.35,.46],357],
  ['01 / SUPPORT A','肘下独立支撑','默认显示肘托装配状态。两块金色方垫承担静载，金色圆柱是软触头。橙红色薄膜用来检测接触，右侧绿色小板是反射传感器。',[['底脚','64 × 56 × 8 mm'],['斜面角','16°'],['两处硬垫','各 7 × 6 × 3.8 mm'],['中心基准高度','150.46 mm']],'黑白标记贴在 J23 上，显示原臂时才会出现。拆分模式用来识别零件，间距不代表真实安装间隙。','薄膜引尾悬出约 19 mm。引尾固定、板件防脱和软触头预压尚未定型。禁止直接加工。','肘托 STEP','A-Elbow-support.step',[-108,-20,56],[.65,-1.5,.45],212],
  ['02 / STOP B','可拆折叠挡块','挡块随 J23 大臂一起转动，顶端接触 J5A 金属腹板下侧。接触点靠近 J4 轴线所在的中面，避免把力直接加在腕部相机上。',[['拟增孔','2 × M3，间距 8 mm'],['接触片','11 × 3.5 × 1.5 mm'],['距肘轴名义力臂','111.5 mm'],['改动对象','J23 评审副本']],'先实测 J3 是否独立下垂，再决定要不要加工 B。可用左下角显示原臂，或拖动拆分滑块查看螺钉和接触片。','落座时转动 J4 会在挡块边缘产生干涉，必须先离座。孔位尚未做强度验收。','挡块 STEP','B-Fold-stop.step',[3,11,146],[.72,1.36,.86],64],
  ['03 / WITNESS','独立核对姿态','T1 在大臂，T2 在 J4 后的前臂结构件，T3 在 J5 后、J6 旋转轴之前的壳体。三块板都读静态重力方向。',[['倾角板预留','18 × 8 mm'],['J1 复核','双反射头和黑白标记'],['J2～J5','比对三维重力方向'],['单圈对应关节角','7.20°']],'三个倾角站可交叉识别局部错圈。光学目标负责补足绕竖直轴转动时的盲区。板件位置与尺寸为设计预留。','只能在静止且已标定的停靠位置比对。断线、强光、基准松动或读数冲突都应拒绝放行。','查看计算','#signal',[-18,-5,150],[.56,-1.25,.77],240],
  ['04 / ORIGINAL','先核对原机止挡','原装 STEP 的 J1 凸台和 J23 止挡面几乎贴合。金色和青色标出两侧材料，色带加粗便于辨认。为避免遮挡，默认只显示相关原件。',[['凸台顶面','Z = 95.000 mm'],['J23 对应面','Z = 95.025 mm'],['投影重合面积','43.14 mm²'],['CAD 名义间隙','0.025 mm']],'对照现场零件与独立角度基准，检查限位面、装配方向和零位偏置。读数差不能直接换成垫高尺寸。','0.025 mm 是模型值。把日志中的 −2.88° 原样套入模型，两零件已相交。','查看实测记录','#proof',[-6,18.75,95.01],[-.16,1.4,.05],46]
];
const anchors=[
 [['A',[-106,-29,87],1],['B',[8,13,148],2],['T',[23,9,189],3]],
 [['A1',[-106,-32,-18],1],['A4',[-110,-28,97],1],['C',[-95,-21,120],3]],
 [['B1',[3,20,146],2],['B2',[12,-1,154],2]],
 [['T1',[-65,-20,112],3],['T2',[21,8,192],3],['T3',[81,-2,173],3],['C',[-95,-21,121],1]],[]];
function rotate(d){spin=Math.atan2(d[1],d[0]);elev=Math.atan2(d[2],Math.hypot(d[0],d[1]));draw()}
function mode(i){
 tab=Number(i);let v=specs[tab];
 document.querySelectorAll('#tabs button').forEach((b,n)=>b.classList.toggle('sel',n===tab));
 $('key').textContent=v[0];$('title').innerHTML=v[1];$('intro').textContent=v[2];
 $('facts').innerHTML=v[3].map(a=>'<div class="row"><span>'+a[0]+'</span><b>'+a[1]+'</b></div>').join('');
 $('action').textContent=v[4];$('focus').textContent=v[5];$('open').textContent=v[6]+' ↗';$('open').setAttribute('href',v[7]);
 $('stamp').innerHTML='<strong>'+['停靠总成','肘下承托','折叠限位','独立复核','原机零件'][tab]+'</strong>'+(tab===4?'FACTORY · BASE / mm':'D1 · REVIEW / mm');
 $('ghost').checked=[2,3].includes(tab);$('explode').value=0;$('pins').checked=!shot;
 $('ghost').disabled=tab===4;$('explode').disabled=tab===4;$('showarm').disabled=tab===4;
 $('tags').innerHTML='';pins=anchors[tab].map(([name,pos,index])=>{let b=document.createElement('button');b.className='pin '+(name==='B'||name==='B2'?'amber':name.startsWith('T')?'dark':'');b.innerText=name;b.title=specs[index][1].replace('<br>','');b.onclick=()=>{if(index===tab){zoom=Math.min(zoom*1.65,6);center=pos.slice();draw()}else mode(index)};$('tags').appendChild(b);return [b,pos]});
 arm=tab!==2&&tab!==1;zoom=1;center=v[8].slice();span=v[10];rotate(v[9]);style();
}
function style(){
 let g=$('ghost').checked,alpha=Number($('explode').value)/100;
 if(tab===1&&alpha>0)arm=false;
 $('showarm').innerText=arm?'隐藏原臂':'显示原臂';
 if(tab===1)$('stamp').innerHTML='<strong>'+(alpha>0?'拆分示意 · '+Math.round(100*alpha)+'%':arm?'肘托与原臂':'肘托装配 · 17 件')+'</strong>'+(alpha>0?'零件已分开，非实际间隙':arm?'黑白标记随臂安装':'拆分 0% · 名义贴合');
 if(!controls)return;
 actors.forEach(({mesh:m,meta:d})=>{
 const old=d.sector==='arm'||d.sector==='tool',a=d.sector==='A',b=d.sector==='B',s=d.sector==='S',t=d.sector==='T',cut=d.sector==='cut';
 let keep=tab===4?(cut||d.name==='0'||d.name==='21'):(old?arm:!cut);
 if(!old&&!cut){if(tab===1)keep=(a||s);if(tab===2)keep=b; if(d.name.startsWith("C05_"))keep=keep&&arm;}
 m.visible=keep;
 if(old){
   let ghost=g||(tab===4);
   if(ghost&&tab!==4&&d.sector==='arm'&&![0,21,33,32,89,118,142,168,169,74,106,13,18,26,27,119,130].includes(+d.name))m.visible=false;
   m.material.transparent=ghost;m.material.opacity=ghost?(tab===4?.16:tab===2?.055:.10):1;
   m.material.depthWrite=!ghost;m.renderOrder=ghost?2:0;m.material.side=ghost?T.FrontSide:T.DoubleSide;m.material.needsUpdate=true;
 }
 if(!old&&!cut){let disp=d.explode;
 if(d.name.startsWith('C05_'))disp=[0,0,0];
 if(d.name.startsWith('C04_'))disp=[9,0,42];
 if(d.name==='C02_FlexButton')disp=[0,-10,50];
 if(d.name.startsWith('A06_'))disp=[0,0,95];
 m.position.fromArray(disp).multiplyScalar(alpha);m.material.emissive.setHex(tab===3&&(s||t)?0x11453a:0);}
 });
 ground.visible=grid.visible=tab!==4&&tab!==2&&(arm||tab===1)&&(!shot||tab===0);
 draw()
}
function draw(){if(controls&&!requested){requested=true;requestAnimationFrame(render)}}
function render(){
 requested=false;
 let w=$('stage').clientWidth,h=$('stage').clientHeight;
 if(!w||!h)return;
 if(canvas.clientWidth!==w||canvas.clientHeight!==h||renderer.__w!==w||renderer.__h!==h){renderer.setSize(w,h,false);renderer.__w=w;renderer.__h=h}
 let r=w/h,needW=[475,175,103,370,88][tab],viewSize=Math.max(span,shot?0:needW/r)/zoom;
 if(!shot&&tab===0)viewSize*=1.06;
 if(!shot&&tab===1)viewSize*=1.09;
 if(!shot&&tab===3)viewSize*=1.18;
 if(!shot&&tab===2&&arm===false)viewSize*=.88;
 if(!shot&&$('explode').value>0){let a=+$('explode').value/100;viewSize*=1+.46*a;}
 cam.top=viewSize/2;cam.bottom=-cam.top;cam.left=-viewSize*r/2;cam.right=-cam.left;
 let aim=new T.Vector3().fromArray(center); if(!shot&&tab===0)aim.z+=6;
 if(!shot){let s=+$('explode').value/100;if(tab===1)aim.z+=38*s;if(tab===2){aim.z+=9*s;aim.y+=14*s}}
 cam.up.set(0,0,1);
 cam.position.set(Math.cos(elev)*Math.cos(spin),Math.cos(elev)*Math.sin(spin),Math.sin(elev)).multiplyScalar(900).add(aim);
 cam.lookAt(aim);cam.updateProjectionMatrix();cam.updateMatrixWorld();
 renderer.render(scene,cam);
 pins.forEach(([b,p])=>{let v=new T.Vector3(...p).project(cam);b.style.left=(v.x+1)*w/2+'px';b.style.top=(1-v.y)*h/2+'px';b.style.display=$('pins').checked&&$('explode').value==0&&!shot?'flex':'none'});
 window.DONE=true;
}
function setCam(vec){zoom=1;center=specs[tab][8].slice();rotate(vec)}
$('next').onclick=()=>mode((tab+1)%5);$('reset').onclick=()=>mode(tab);
$('side').onclick=()=>setCam([0,tab===4||tab===2?1:-1,0]);$('iso').onclick=()=>setCam(specs[tab][9]);$('plan').onclick=()=>setCam([0,-.001,1]);
$('showarm').onclick=()=>{arm=!arm;if(arm&&tab===1)$('explode').value=0;style()};
['pins','explode','ghost'].forEach(id=>$(id).oninput=style);
document.querySelectorAll('#tabs button').forEach((b,i)=>b.onclick=()=>mode(i));
let drag=null;
canvas.oncontextmenu=e=>e.preventDefault();
canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY,e.button];canvas.setPointerCapture(e.pointerId)};
canvas.onpointerup=canvas.onpointercancel=e=>drag=null;
canvas.onpointermove=e=>{if(!drag||!controls)return;let dx=e.clientX-drag[0],dy=e.clientY-drag[1];
 if(drag[2]===2||e.shiftKey){let u=(cam.top-cam.bottom)/canvas.clientHeight,r=new T.Vector3().setFromMatrixColumn(cam.matrixWorld,0),up=new T.Vector3().setFromMatrixColumn(cam.matrixWorld,1);
 center=new T.Vector3(...center).addScaledVector(r,-dx*u).addScaledVector(up,dy*u).toArray()
 }else{spin-=dx*.009;elev=Math.min(1.56,Math.max(-1.53,elev+dy*.009))}
 drag[0]=e.clientX;drag[1]=e.clientY;draw()};
canvas.onwheel=e=>{e.preventDefault();zoom=Math.min(9,Math.max(.42,zoom*Math.exp(-Math.max(-240,Math.min(240,e.deltaY))*.0016)));draw()};
canvas.ondblclick=()=>mode(tab);
function actor(d,geo){
 let mat=new T.MeshStandardMaterial({color:d.c,metalness:d.sector==='arm'?.24:.19,roughness:.52,side:T.DoubleSide});
 let mesh=new T.Mesh(geo,mat);
 scene.add(mesh);actors.push({mesh,meta:d});
}
let initial=Math.min(4,Math.max(0,parseInt(P.get('mode'))||0));mode(initial);
async function boot(){
 T=await import('data:text/javascript;base64,@THREE@');
 renderer=new T.WebGLRenderer({canvas,antialias:true,alpha:true,preserveDrawingBuffer:true,powerPreference:'low-power'});
 renderer.setPixelRatio(Math.min(shot?1:1.6,devicePixelRatio));
 renderer.outputColorSpace=T.SRGBColorSpace;
 scene=new T.Scene();cam=new T.OrthographicCamera(-1,1,1,-1,.1,2200);
 scene.add(new T.HemisphereLight(0xf7fcff,0xece5dc,1.8));
 for(let [x,y,z,w,c] of [[-140,-270,350,2,0xfff8ed],[110,170,200,1.6,0xe4f0ff],[245,-60,30,.56,0xffffff]]){
   let l=new T.DirectionalLight(c,w);l.position.set(x,y,z);scene.add(l)
 }
 let raw=Uint8Array.from(atob('@DATA@'),s=>s.charCodeAt(0));
 let payload=await new Response(new Blob([raw]).stream().pipeThrough(new DecompressionStream('gzip'))).json();
 payload.forEach(d=>{
    let b=Uint8Array.from(atob(d.buf),s=>s.charCodeAt(0));d.buf=null;
    let vs=new Float32Array(new Int16Array(b.buffer,0,d.n*3)), ns=new Float32Array(new Int8Array(b.buffer,d.n*6,d.n*3));
    for(let i=0;i<vs.length;i++){vs[i]/=100;ns[i]/=126}
    let geo=new T.BufferGeometry();geo.setAttribute('position',new T.BufferAttribute(vs,3));geo.setAttribute('normal',new T.BufferAttribute(ns,3));
    actor(d,geo);
 });
 // Two original stop faces in factory coordinates. Original arm solids are parked 1 deg inside.
 for (let [p,sz,c] of [[[-6,18.75,94.6],[8.02,5.52,.8],'#e1a036'],[[-5.636,20,95.425],[10.62,9,.8],'#008478']]){
   let geo=new T.BoxGeometry(...sz);geo.translate(...p);actor({name:'stop',sector:'cut',c:c},geo);
 }
 let obj=actors.find(x=>x.meta.name==='21');let restGeo=obj.mesh.geometry.clone();restGeo.translate(-35,0,-109);restGeo.rotateY(-Math.PI/180);restGeo.translate(35,0,109);
 actor({name:'stock',sector:'cut',c:'#53616a'},restGeo);
 let origStyle=style;
 style=function(){origStyle();let o=actors.at(-1).mesh;
   if(tab===4){obj.mesh.visible=false;o.material.transparent=true;o.material.opacity=.16;o.material.depthWrite=false;o.material.side=T.FrontSide;o.material.needsUpdate=true;o.renderOrder=2}
 };
 grid=new T.GridHelper(720,36,0x829c99,0xa8b9b6);grid.rotation.x=Math.PI/2;grid.position.z=-24.7;grid.material.transparent=true;grid.material.opacity=.34;grid.material.depthWrite=false;scene.add(grid);
 ground=new T.Group();scene.add(ground);
 for(const [x,y,s,t] of [[0,0,222,184],[-108,-20,125,93]]){
  let cv=document.createElement('canvas');cv.width=256;cv.height=256;let ctx=cv.getContext('2d'),g=ctx.createRadialGradient(128,128,0,128,128,128);
  g.addColorStop(0,'rgba(23,45,50,.32)');g.addColorStop(.52,'rgba(23,45,50,.18)');g.addColorStop(1,'rgba(23,45,50,0)');ctx.fillStyle=g;ctx.fillRect(0,0,256,256);
  let plane=new T.Mesh(new T.PlaneGeometry(s,t),new T.MeshBasicMaterial({map:new T.CanvasTexture(cv),transparent:true,depthWrite:false}));plane.position.set(x,y,-24.62);ground.add(plane)
 }
 $('load').hidden=true;controls=true;
 mode(initial);new ResizeObserver(draw).observe($('stage'));
 window.inspectDock=()=>actors.filter(x=>x.mesh.visible).map(x=>[x.meta.name,...x.mesh.position.toArray()]);
 window.preview=function(i,dir,aim,sz,only=false,explode=0,ghost=false){mode(i);if(dir)rotate(dir);if(aim)center=aim;if(sz)span=sz;arm=!only;$('explode').value=explode;$('ghost').checked=ghost;style();window.DONE=false;draw()};
}
boot().catch(e=>{console.error(String(e));$('load').innerText='当前浏览器无法显示三维图，请使用下方评审图。';$('load').style.top='80%';$('img').src='D1-overview.png';$('img').hidden=false;});
