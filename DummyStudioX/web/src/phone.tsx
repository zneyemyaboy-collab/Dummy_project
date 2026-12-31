import React,{useEffect,useLayoutEffect,useMemo,useRef,useState} from "react";
import {createRoot} from "react-dom/client";
import {Activity,AlertTriangle,Axis3d,Box,Check,ChevronDown,Expand,Focus,Gauge,Layers,LoaderCircle,
  Maximize2,Minimize2,MonitorSmartphone,Pause,Play,Plus,Radio,Redo2,RotateCcw,Route,Scan,ScreenShareOff,
  SkipBack,SkipForward,SlidersHorizontal,Smartphone,Undo2,VideoOff,Wifi,WifiOff,X} from "lucide-react";
import {timeLabel,defaultFlags,transforms,xyz,ViewName,Waypoint} from "./model";
import {phaseLabel} from "./observe";
import {Viewport} from "./viewport";
import {PhoneLink,Feedback} from "./phone-link";
import {SharedState} from "./phone-types";
import {Board,HistoryTransport,ObservationBoard,PoseBoard,TeachBoard,tag} from "./PhoneControls";
import "./phone.css";
import "./phone-panels.css";
import "./roman.css";

const tabs=[["pose","关节",SlidersHorizontal],["tcp","末端",Axis3d],["teach","示教",Route],["observe","观测",Radio]] as const;
const views=[["iso","透视"],["front","正视"],["side","侧视"],["top","俯视"],["wrist","腕部"],["base","底座"]] as const;
const poses=[["work","工作位"],["home","原点"],["resting","收纳位"],["observation","观察位"]] as const;
const graphics={...defaultFlags,probe:false,fast:true};
const logo=<div className="wordmark"><img src="/logo.svg" alt=""/><b>Dummy Studio <i>X</i></b></div>;

async function wide(){
  try{
    if(document.fullscreenElement){await document.exitFullscreen();return}
    if(document.documentElement.requestFullscreen)await document.documentElement.requestFullscreen({navigationUI:"hide"});
    const orientation=screen.orientation as ScreenOrientation&{lock?:(v:string)=>Promise<void>};
    if(orientation?.lock)await orientation.lock("landscape");
  }catch{/* iOS 等环境依赖系统旋转 */}
}

function Gate({f,link}:{f:Feedback;link:PhoneLink}){
  const [pin,Pin]=useState("");
  const enter=f.phase==="pin",over=f.phase==="ended";
  return <main className="gate"><section>
    {logo}
    {enter?<form onSubmit={e=>{e.preventDefault();if(pin.length===6)link.join(pin)}}>
      <h1>连接电脑工作台</h1>
      <p>请输入电脑「手机同步」中的六位配对码</p>
      <input type="text" aria-label="配对码" autoComplete="one-time-code" inputMode="numeric" maxLength={6} value={pin}
        onChange={e=>Pin(e.target.value.replace(/\D/g,"").slice(0,6))} placeholder="000000"/>
      <button className="accent" disabled={pin.length!==6}>连接</button>
      {f.reason&&<small role="alert" className="alert">{f.reason}</small>}
    </form>:over?<><WifiOff/><h2>{f.reason}</h2><p>重新连接时，请扫描电脑上的新二维码。</p>
      <button className="sub" onClick={()=>location.reload()}>输入新配对码</button></>:
      <><LoaderCircle className="spin"/><h2>{f.phase==="retry"?"正在重新连接电脑":f.renderError||f.phase==="live"&&(f.state?"正在加载三维模型":"正在同步姿态")||"正在配对"}</h2>
        {f.renderError?<button className="sub" onClick={()=>void link.loadModel()}>重新加载模型</button>:null}
        {f.phase==="retry"&&<p>离线操作不会发送，重连后以电脑为准。</p>}</>}
  </section></main>
}

function Cameras({f,s}:{f:Feedback;s:SharedState}){
  const [zoom,Zoom]=useState("");
  const v=f.video,p=s.obs.pair;
  const ready=!!v&&!!s.obs.sample&&!!p&&(!s.obs.sync||p.id===v.number&&!!p.q);
  return <div className={"camera-wall"+(zoom?" enlarged":"")}>
    {(["top","wrist"] as const).map((side,i)=>{
      const name=i?"腕部":"俯视";
      return <button aria-label={zoom?"还原画面":"放大"+name} key={side} hidden={!!zoom&&side!==zoom} onClick={()=>Zoom(zoom?"":side)}>
        {ready?<img src={v[side]} alt={name+"实时画面"} draggable={false}/>:<div className="no-video"><VideoOff/><span>等待新画面</span></div>}
        <b>{name}{ready&&<small>{p.fps[i]?.toFixed(1)} fps</small>}</b>
        {zoom?<Minimize2/>:<Maximize2/>}
      </button>
    })}
  </div>
}

function Transport({s,link}:Board){
  if(s.trial){
    const t=s.trial,stop=t.pending||t.running||!t.duration;
    return <div className="history-transport trial-transport">
      <button className="play" disabled={stop} aria-label={t.playing?"暂停试验回放":"播放试验回放"}
        onClick={()=>link.send("trialPlay",!t.playing)}>{t.playing?<Pause fill="currentColor"/>:<Play fill="currentColor"/>}</button>
      <input aria-label="试验回放进度" type="range" min={0} max={1} step={.0001} disabled={stop}
        value={t.duration?t.clock/t.duration:0} style={{"--fill":(t.duration?100*t.clock/t.duration:0)+"%"} as React.CSSProperties}
        onChange={e=>link.send("trialSeek",+e.target.value)}/>
      <b>{timeLabel(t.clock,1)} / {timeLabel(t.duration,1)}</b>
    </div>
  }
  const end=s.marks[s.marks.length-1]||0;
  if(s.page==="observe"){
    if(s.obs.history>=0)return null;
    const p=s.obs.pair;
    return <div className="live-stats">
      <Activity/><span>{s.obs.sample?s.obs.sample.hz.toFixed(1)+" Hz":"等待反馈"}</span>
      {p?<span>图对时差 {p.skew.toFixed(1)} ms</span>:<span>设备由电脑连接</span>}
      {s.obs.mode==="dual"&&<span>板温 {s.obs.temps.map(t=>t==null?"—":t.toFixed(0)).join(" / ")} ℃</span>}
    </div>
  }
  return <div className="transport">
    <button aria-label="上一点位" onClick={()=>link.send("previous")}><SkipBack fill="currentColor"/></button>
    <button className="play" aria-label={s.playing?"暂停预演":"播放预演"} disabled={!s.playing&&(!end||s.planning||s.draft)}
      onClick={()=>link.send("play",!s.playing)}>{s.planning?<LoaderCircle className="spin"/>:s.playing?<Pause fill="currentColor"/>:<Play fill="currentColor"/>}</button>
    <button aria-label="下一点位" onClick={()=>link.send("next")}><SkipForward fill="currentColor"/></button>
    <div className="timeline">
      <div><b>{s.selected>=0?tag(s.selected):"预演"}</b><span>{s.draft?"已修改":end?timeLabel(s.time,1)+" / "+timeLabel(end,1):"待规划"}</span></div>
      <input type="range" aria-label="预演进度" min="0" max="1" step="0.0001" value={end?s.time/end:0} disabled={!end||s.draft}
        style={{"--fill":(end?100*s.time/end:0)+"%"} as React.CSSProperties} onChange={e=>link.send("seek",+e.target.value)}/>
    </div>
    {s.page==="teach"?<label className="speed">{s.p.speed}<small>°/s</small><ChevronDown/>
      <select aria-label="关节速度上限" value={s.p.speed} disabled={s.playing||s.draft||s.selected<0}
        onChange={e=>link.send("speed",+e.target.value)}>
        {[...new Set([...Array.from({length:20},(_,i)=>i+1),s.p.speed])].sort((a,b)=>a-b)
          .map(v=><option key={v} value={v}>{v} °/s</option>)}
      </select></label>:
      <button className="accent record" aria-label="记录点位" disabled={s.playing||!!s.collision||s.p.points.length>=48}
        onClick={()=>link.send("record")}><Plus/>记录<span>点位</span></button>}
  </div>
}

function TrialBoard({s,link,model}:Board){
  const t=s.trial!;
  const q=t.pose.q,actual=t.measured?.q;
  return <div className="watch-board trial-board">
    <div className="section-title"><h2>{t.title}</h2>
      <button aria-pressed={s.path} disabled={!t.duration||t.kind==="twin"}
        onClick={()=>link.send("trialPath",!s.path)}><Route/>轨迹</button></div>
    {t.kind==="plane"?<div className="watch-empty"><Scan/><b>请在电脑上查看顶视复核</b></div>:
    <div className="readings">
      <div><span>关节</span><span>目标 °</span><span>{actual?"对照 °":"下限 °"}</span><span>{actual?"偏差 °":"上限 °"}</span></div>
      {q.map((angle,i)=><div key={i} className={t.alertAxis===i?"alert":""}>
        <b>J{i+1}</b><b>{angle.toFixed(2)}</b><span>{actual?actual[i].toFixed(2):model.limits[i][0]}</span>
        <span>{actual?(actual[i]-angle).toFixed(2):model.limits[i][1]}</span>
      </div>)}
    </div>}
    <div className="read-meta"><span>{t.detail}</span><span>{t.count?(t.index+1)+" / "+t.count+" 帧":"—"}</span></div>
    <small className="bench-tip">在电脑切换试验，手机可控制离线回放。</small>
  </div>
}

function Controller({f,s,model,link}:Board&{f:Feedback}){
  const [chosen,Choose]=useState(0),[component,Component]=useState(0);
  const [view,View]=useState<string>("iso"),[popup,Popup]=useState<""|"views"|"network"|"presets">("");
  const [video,Video]=useState(true),[error,Fail]=useState(false),[full,Full]=useState(!!document.fullscreenElement);
  const [grid,Grid]=useState(true);
  const stage=useRef<HTMLDivElement>(null),vp=useRef<Viewport|null>(null);
  const watch=s.page==="observe",tcp=s.page==="tcp",teach=s.page==="teach";
  const index=tcp?component:chosen,trial=s.trial;
  const obs=s.obs, sample=obs.sample, history=watch&&obs.history>=0;
  const cameras=watch&&obs.mode==="dual"&&obs.enabled&&video&&f.cameras;
  const measuredKey=(watch||s.page==="pose"||tcp)&&sample?
    ((watch&&obs.sync&&obs.pair?.q?obs.pair.q:sample.q).join(",")):"";
  const actual=useMemo<Waypoint|undefined>(()=>measuredKey?{name:"实测",q:measuredKey.split(",").map(Number),gap:25}:undefined,[measuredKey]);
  const measured=trial?.measured??actual;
  const flags=useMemo(()=>({...graphics,grid,path:s.path&&!watch}),[grid,s.path,watch]);
  const sharedPose=useMemo(()=>s.pt,[s.pt.q.join(","),s.pt.gap]);
  const pose=trial?.pose??sharedPose,tool=trial?"gripper_center":s.tool;
  const xyzNow=xyz(transforms(model,measured?.q??pose.q)[tool]).xyz;
  const bind={s,model,link};
  const choose=(i:number)=>{
    if(tcp){Component(i);return}
    Choose(i);link.send("select",undefined,i);
  };
  const tap=useRef((i:number)=>{});
  tap.current=i=>{if(i>=0&&s.page==="pose"&&!s.playing&&!s.blocked)choose(i)};
  useEffect(()=>{
    if(s.pinned>=0&&s.pinned<6)Choose(s.pinned)
  },[s.pinned]);
  useEffect(()=>{Popup("")},[s.page]);
  useEffect(()=>{
    const onFull=()=>Full(!!document.fullscreenElement);
    document.addEventListener("fullscreenchange",onFull);
    return ()=>document.removeEventListener("fullscreenchange",onFull)
  },[]);
  useLayoutEffect(()=>{
    try{
      if(!stage.current)return;
      const v=vp.current=new Viewport(stage.current,model,f.bytes!,{
        select:i=>tap.current(i),box:()=>{},camera:()=>View("custom"),drag:()=>{}
      },()=>{document.body.dataset.ready="yes"},true);
      return ()=>{v.dispose();vp.current=null;delete document.body.dataset.ready}
    }catch(e){Fail(true);console.error(e)}
  },[model]);
  useLayoutEffect(()=>{
    if(cameras)return;
    vp.current?.set({pose,measured,compare:trial?trial.compare:!watch||obs.overlay,flags,playing:trial?trial.playing||trial.running:s.playing,theme:"night",
      plan:s.track,tool,boxes:trial?.boxes??s.p.boxes,activeBox:-1,mode:"select",collision:!trial&&!!s.collision,
      alertAxis:trial?.alertAxis,hot:trial?trial.alertAxis:!watch&&!tcp&&!teach&&chosen<6?chosen:-1});
  },[pose,measured,flags,s.playing,tool,s.track,s.p.boxes,s.collision,chosen,watch,tcp,teach,cameras,obs.overlay,trial]);
  function frame(v:ViewName){
    View(v);Popup("");
    vp.current?.frame(v,v==="iso",true)
  }
  const status=watch?(obs.phase==="off"?"等待设备":phaseLabel[obs.phase]||"观测"):measured?"实测对照":"仿真";
  const text=f.message||s.blocked||(!watch&&(s.notice||!trial&&s.collision&&s.collision.join(" · ")+" 包络重叠"));
  return <main className="controller" data-page={s.page}>
    <header className="band">
      {logo}
      <span className={"mode-label"+(watch?" observed":"")}>{trial?"离线仿真":status}</span>
      <div className="flex"/>
      <button aria-label="连接详情" className={"link-meter"+((f.lag??0)>120?" slow":"")} onClick={()=>Popup("network")}>
        <Wifi/><b>{f.lag===undefined?"—":Math.round(f.lag)}<small> ms</small></b></button>
      {document.fullscreenEnabled&&<button aria-label={full?"退出全屏":"全屏"} className="full-button" onClick={()=>void wide()}>{full?<Minimize2/>:<Maximize2/>}</button>}
    </header>
    <nav className="modes">
      {trial?<div className="trial-cap"><Gauge/>虚拟试验台<small>跟随电脑</small></div>:
        tabs.map(([page,label,Icon])=><button aria-selected={page===s.page} key={page} disabled={!!s.blocked}
        onClick={()=>{if(s.page!==page)link.send("page",page)}}><Icon/>{label}</button>)}
    </nav>
    <section className="scene">
      <div className="world">
        <div className="view" ref={stage}/>
        {error&&<div className="error-state"><AlertTriangle/>三维渲染不可用，仍可调姿</div>}
        {!cameras&&<>
          <div className="view-tools">
            <button aria-label="切换视角" onClick={()=>Popup("views")}><Box/>{views.find(a=>a[0]===view)?.[1]||"视角"}<ChevronDown/></button>
            {!watch&&!teach&&!trial&&<button aria-label="预设姿态" disabled={s.playing} onClick={()=>Popup("presets")}><Scan/>预设</button>}
          </div>
          <div className="right-tools">
            <button aria-label="整机取景" onClick={()=>frame("iso")}><Focus/></button>
            {!watch&&!trial&&<><button aria-label="撤销" disabled={!s.canUndo||s.playing} onClick={()=>link.send("undo")}><Undo2/></button>
              <button aria-label="重做" disabled={!s.canRedo||s.playing} onClick={()=>link.send("redo")}><Redo2/></button></>}
          </div>
          {s.draft&&!watch&&!trial&&<button aria-label="恢复所选点位" className="restore" onClick={()=>link.send("restore")}><RotateCcw/>还原</button>}
          <div className="coordinates">
            {watch&&!measured?<span>仅显示仿真</span>:<>{["X","Y","Z"].map((a,i)=><span key={a}><b>{a}</b>{xyzNow[i].toFixed(1)}</span>)}<small>mm</small></>}
          </div>
        </>}
        {cameras&&<Cameras f={f} s={s}/>}
        {text&&<div className="msg" role="status"><AlertTriangle/><span>{text}</span></div>}
      </div>
      {history?<HistoryTransport {...bind}/>:<Transport {...bind}/>}
    </section>
    <aside className="rail" aria-label="控制面板">
      {trial?<TrialBoard {...bind}/>:watch?<ObservationBoard {...bind} video={f.cameras} view={video} toggle={()=>Video(!video)}/>:
       teach?<TeachBoard {...bind}/>:<PoseBoard {...bind} index={index} pick={choose}/>}
    </aside>
    {popup&&<div className="veil" onPointerDown={e=>{if(e.target===e.currentTarget)Popup("")}}>
      <section className="pop" role="dialog">
        <div className="section-title"><h2>{popup==="views"?"三维视角":popup==="presets"?"预设姿态":"手机同步"}</h2>
          <button aria-label="关闭" onClick={()=>Popup("")}><X/></button></div>
        {popup==="views"?<>
          <div className="view-choice">{views.map(([key,label])=><button key={key} aria-pressed={view===key} onClick={()=>frame(key)}>{label}</button>)}</div>
          <div className="toggle-pair"><button className="grid-toggle" aria-pressed={grid} onClick={()=>Grid(!grid)}><Layers/>桌面网格{grid&&<Check/>}</button>
            {!watch&&!trial&&<button className="grid-toggle" aria-pressed={s.path} onClick={()=>link.send("path",!s.path)}><Route/>末端轨迹{s.path&&<Check/>}</button>}</div></>:
          popup==="presets"?<div className="pose-choice">{poses.map(([key,label])=><button key={key}
            onClick={()=>{link.send("preset",key);Popup("")}}>{label}</button>)}</div>:
          <div className="network">
            <p><MonitorSmartphone/> {location.host}</p><p><Wifi/> 网络往返 {f.lag?.toFixed(1)??"—"} ms</p>
            <p><Activity/> 最近操作回执 {f.ackMs==null?"尚未操作":f.ackMs.toFixed(1)+" ms"}</p>
            <small>局域网直连 · 仅仿真和只读观测<br/>{f.cameras?"已允许共享电脑观测画面":"未开启画面分享"}</small>
            <button className="sub" onClick={()=>link.leave()}><ScreenShareOff/>结束同步</button>
          </div>}
      </section>
    </div>}
    <div className="portrait"><Smartphone/><h1>请将手机横过来</h1>
      <p>已连接 Dummy Studio X，解除竖屏锁定后旋转手机。</p>
      {document.fullscreenEnabled&&<button className="accent" onClick={()=>void wide()}><Expand/>横屏全屏</button>}</div>
  </main>
}

function App(){
  const [f,set]=useState<Feedback>({phase:"joining",reason:"",cameras:false});
  const [link]=useState(()=>new PhoneLink(set));
  useEffect(()=>{link.start();return ()=>link.dispose()},[]);
  return f.phase==="live"&&f.state&&f.model?<Controller link={link} s={f.state} model={f.model} f={f}/>:<Gate f={f} link={link}/>
}

createRoot(document.getElementById("root")!).render(<App/>);
