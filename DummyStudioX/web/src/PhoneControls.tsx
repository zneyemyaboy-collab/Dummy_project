import React,{useEffect,useRef,useState} from "react";
import {ArrowDown,ArrowDownToLine,ArrowUp,Check,ChevronRight,ChevronsLeftRight,ChevronsRightLeft,Clock3,
  History,Layers,LockKeyhole,LockKeyholeOpen,Pause,PencilLine,Play,Plus,RefreshCw,Repeat2,RotateCcw,Trash2,Video,X} from "lucide-react";
import {Jog,axisTitles} from "./instruments";
import {crop,Model,round,timeLabel,transforms,uiNames,xyz} from "./model";
import type {SharedState} from "./phone-types";
import type {PhoneLink} from "./phone-link";
import {phaseLabel} from "./observe";

export type Board={link:PhoneLink;s:SharedState;model:Model};
const names=["X","Y","Z","RX","RY","RZ"];
const axisName=(i:number)=>i===6?"夹爪":"J"+(i+1);
const unit=(mm:boolean)=>mm?"mm":"°";
const fix=(x:number)=>Math.abs(x)<.05?"0.0":x.toFixed(1);
export const tag=(i:number)=>"P"+String(i+1).padStart(2,"0");
type MeterProps={name:string;value:number;step:number;mm:boolean;min:number;max:number;busy:boolean;
  set:(value:number,end:boolean)=>void};

function Keypad({name,value,min,max,mm,set,close}:MeterProps&{close:()=>void}){
  const [input,Input]=useState(fix(value)),[fresh,Fresh]=useState(true);
  const num=Number(input);
  const valid=Number.isFinite(num)&&input!==""&&num>=min&&num<=max;
  function digit(d:string){
    let next=fresh?"":input;
    if(d==="±")next=input.startsWith("-")?input.slice(1):"-"+input;
    else if(d==="⌫")next=input.slice(0,-1);
    else if(d===".")next=next.includes(".")?next:next===""?"0.":next==="-"?"-0.":next+".";
    else next+=d;
    if(next.length<=8&&/^-?\d*(\.\d{0,2})?$/.test(next)){Input(next);Fresh(false)}
  }
  return <div className="veil" onPointerDown={e=>{if(e.target===e.currentTarget)close()}}>
    <section className="keypad" role="dialog" aria-label="输入目标值">
      <div><button aria-label="取消输入" onClick={close}><X/></button><b>{name}</b>
        <output className={valid?"":"alert"}>{input||"—"} <small>{unit(mm)}</small></output>
        <small>{min} 至 {max} {unit(mm)}</small>
        <button className="accent" disabled={!valid} onClick={()=>{set(num,true);close()}}><Check/>确定</button></div>
      <div className="keys">{["1","2","3","⌫","4","5","6","±","7","8","9",".","0"].map(d=>
        <button disabled={d==="±"&&min>=0} key={d} onClick={()=>digit(d)}>{d}</button>)}</div>
    </section>
  </div>
}

// 触屏刻度盘采用相对位移。每 11 px 为一格，向右拖动增大，换挡不跳数。
function Meter(props:MeterProps){
  const {name,value,min,max,step,busy,set,mm}=props;
  const [open,Open]=useState(false),[target,Target]=useState<number|null>(null);
  const drag=useRef<{id:number;from:number;x:number;last:number}|null>(null);
  const move=useRef(0),next=useRef<number|null>(null),apply=useRef(set);apply.current=set;
  const release=()=>{
    drag.current=null;Target(null);cancelAnimationFrame(move.current);move.current=0;next.current=null;
  };
  useEffect(()=>{
    window.addEventListener("blur",release);document.addEventListener("visibilitychange",release);
    return ()=>{window.removeEventListener("blur",release);document.removeEventListener("visibilitychange",release);cancelAnimationFrame(move.current)}
  },[]);
  useEffect(()=>{if(busy){release();Open(false)}},[busy]);
  function slide(e:React.PointerEvent,done=false){
    const d=drag.current;
    if(!d||e.pointerId!==d.id||busy)return;
    const v=round(crop(d.from+Math.round((e.clientX-d.x)/11)*step,min,max),2);
    if(done){
      release();
      if(v!==d.from||d.last!==d.from)set(v,true);
      return;
    }
    if(d.last===v)return;
    const firstMove=d.last===d.from;
    Target(v);next.current=v;d.last=v;
    if(firstMove&&!move.current){apply.current(v,false);return}
    if(!move.current)move.current=requestAnimationFrame(()=>{
      move.current=0;
      if(next.current!==null)apply.current(next.current,false);
    });
  }
  const now=target??value;
  const center=Math.round(now/step);
  const jog=(dir:number)=>set(round(crop(value+step*dir,min,max),2),true);
  return <>
    <div className="wheel">
      <Jog name={name} direction={-1} disabled={busy||now<=min} onJog={jog}/>
      <div className="ruler" role="slider" aria-label={name+" 微调刻度"} tabIndex={busy?-1:0} aria-disabled={busy}
        aria-valuemin={min} aria-valuemax={max} aria-valuenow={round(now,2)}
        onPointerDown={e=>{
          if(busy||!e.isPrimary||e.button!==0)return;
          e.currentTarget.setPointerCapture(e.pointerId);
          drag.current={id:e.pointerId,from:value,x:e.clientX,last:value};
        }}
        onKeyDown={e=>{if(!busy&&(e.key==="ArrowLeft"||e.key==="ArrowRight"))jog(e.key==="ArrowLeft"?-1:1)}}
        onPointerMove={e=>slide(e)} onPointerUp={e=>slide(e,true)} onPointerCancel={release} onLostPointerCapture={release}>
        <div className="tape" aria-hidden="true">
          {Array.from({length:45},(_,j)=>{
            const k=center+j-22,v=round(k*step,2);
            if(v<min||v>max)return null;
            const mark=k%5===0;
            return <i key={j} className={mark?"major":""} style={{left:"calc(50% + "+((k-now/step)*11)+"px)"}}>
              {mark&&<span>{v}</span>}</i>
          })}
        </div>
        <b className="index-line"/>
      </div>
      <Jog name={name} direction={1} disabled={busy||now>=max} onJog={jog}/>
    </div>
    <button aria-label={name+" 精确输入"} className="angle-value" disabled={busy} onClick={()=>Open(true)}>
      {fix(now)}<small>{unit(mm)}</small>
    </button>
    {open&&<Keypad {...props} close={()=>Open(false)}/>}
  </>;
}

export function PoseBoard({s,link,model,index,pick}:Board&{index:number;pick:(i:number)=>void}){
  const tcp=s.page==="tcp", pose=xyz(transforms(model,s.pt.q)[s.tool]);
  const values=tcp?[...pose.xyz,...pose.rpy]:[...s.pt.q,s.pt.gap];
  const range=tcp?(index<3?[-650,650]:[-180,180]):index===6?[0,60]:model.limits[index];
  const isMM=tcp?index<3:index===6;
  const name=tcp?names[index]:axisName(index);
  const busy=!!s.blocked||s.playing;
  return <div className={"manual"+(tcp?" tcp":"")}>
    <div className="axis-list">
      {values.slice(0,6).map((v,i)=>{
        const [lo,hi]=tcp?(i<3?[-650,650]:[-180,180]):model.limits[i];
        const key=tcp?names[i]:axisName(i);
        const fill=100*crop((v-lo)/(hi-lo),0,1);
        const zero=100*crop(-lo/(hi-lo),0,1);
        const edge=!tcp&&Math.min(v-lo,hi-v)<1.001;
        return <button key={key} aria-label={"选择 "+key} aria-pressed={index===i} disabled={busy} className={edge?"end-stop":""}
          onClick={()=>pick(i)}><span>{key}</span><b>{fix(v)}<small>{tcp&&i<3?"":"°"}</small></b>
          <i><em style={{left:Math.min(fill,zero)+"%",width:Math.abs(fill-zero)+"%"}}/>
            <u style={{left:zero+"%"}}/><strong style={{left:fill+"%"}}/></i></button>
      })}
    </div>
    <div className="vernier">
      <div className="axis-label"><strong>{name}</strong><span>{tcp?(index<3?"平移":"旋转"):index===6?"开口":axisTitles[index]}</span></div>
      <div className="steps">{[.1,1,5].map(n=><button key={n} disabled={busy} aria-pressed={s.increment===n}
        aria-label={"步长 "+n} onClick={()=>link.send("step",n)}>{n}{isMM?"":"°"}</button>)}</div>
      <Meter key={name} name={name} value={values[index]} min={range[0]} max={range[1]} mm={isMM} step={s.increment}
        busy={busy} set={(v,end)=>link.send(tcp?"tcp":"axis",v,index,end)}/>
    </div>
    {tcp?<div className="tool-row">
      <button aria-label="切换控制点" disabled={busy} onClick={()=>link.send("tool",s.tool==="tcp"?"gripper_center":"tcp")}><RefreshCw/>{uiNames[s.tool]}</button>
      <button aria-pressed={s.locked} disabled={busy} onClick={()=>link.send("lock",!s.locked)}>
        {s.locked?<LockKeyhole/>:<LockKeyholeOpen/>}锁定姿态</button>
    </div>:<div className="grip-row">
      <button aria-pressed={index===6} disabled={busy} onClick={()=>pick(6)} aria-label="选择夹爪"><span>夹爪</span><b>{fix(s.pt.gap)}<small> mm</small></b></button>
      <button aria-label="闭合夹爪" disabled={busy} onClick={()=>{pick(6);link.send("axis",0,6)}}><ChevronsRightLeft/></button>
      <input type="range" value={s.pt.gap} aria-label="夹爪开口" min={0} max={60} step={.1} disabled={busy}
        style={{"--fill":(s.pt.gap/60*100)+"%"} as React.CSSProperties}
        onPointerDown={()=>pick(6)} onChange={e=>link.send("axis",+e.target.value,6)}/>
      <button aria-label="张开夹爪" disabled={busy} onClick={()=>{pick(6);link.send("axis",55,6)}}><ChevronsLeftRight/></button>
    </div>}
  </div>
}

export function TeachBoard({s,link}:Board){
  const {p,marks,selected,playing,draft}=s;
  const [ask,Ask]=useState<number|null>(null);
  const [name,Name]=useState<string|null>(null);
  const edit=!playing&&!draft&&selected>=0&&p.points.length>1;
  const ref=useRef<HTMLDivElement>(null);
  useEffect(()=>{
    Ask(null);Name(null);
    ref.current?.querySelector('[aria-current="step"]')?.scrollIntoView({block:"nearest"});
  },[selected,s.revision]);
  return <div className="teach-board">
    <div className="section-title"><h2>示教点位 <small>{p.points.length} / 48</small></h2>
      <button className="blue" disabled={playing||!!s.collision||p.points.length>=48} onClick={()=>link.send("record")}><Plus/>新增</button></div>
    <div ref={ref} className="points">
      {p.points.map((a,i)=><button key={i} onClick={()=>link.send("pick",undefined,i)}
        aria-current={selected===i?"step":undefined} aria-label={"转到 "+tag(i)}>
        <b>{tag(i)}</b><span>{a.name}</span><small>{marks[i]!==undefined?timeLabel(marks[i],1):"—"}</small>
        <ChevronRight/></button>)}
    </div>
    {ask===selected&&edit?<div className="confirm-row">
      <span>删除 {tag(selected)}？</span><button onClick={()=>Ask(null)}>取消</button>
      <button className="alert" onClick={()=>{link.send("remove");Ask(null)}}>确认删除</button>
    </div>:<div className="tools-row">
      <button aria-label="上移点位" disabled={!edit||selected===0} onClick={()=>link.send("up")}><ArrowUp/></button>
      <button aria-label="下移点位" disabled={!edit||selected===p.points.length-1} onClick={()=>link.send("down")}><ArrowDown/></button>
      <button aria-label="重命名点位" disabled={selected<0||playing||draft} onClick={()=>Name(p.points[selected].name)}><PencilLine/></button>
      <button aria-label="删除点位" disabled={!edit} onClick={()=>Ask(selected)}><Trash2/></button>
      <div/>
      <button aria-label="循环预演" aria-pressed={s.loop} onClick={()=>link.send("loop",!s.loop)}><Repeat2/></button>
      <select value={s.rate} aria-label="播放倍速" onChange={e=>link.send("rate",+e.target.value)}>
        {[.25,.5,1,1.5,2,4].map(n=><option key={n} value={n}>{n}×</option>)}
      </select>
    </div>}
    <div className="teach-foot">
      <button disabled={!s.draft||playing} onClick={()=>link.send("restore")}><RotateCcw/>还原</button>
      <button className="accent" disabled={!draft||selected<0||playing||!!s.collision}
        onClick={()=>link.send("update")}><ArrowDownToLine/>更新{selected>=0?" "+tag(selected):"点位"}</button>
    </div>
    {name!==null&&<div className="veil" onPointerDown={e=>{if(e.target===e.currentTarget)Name(null)}}>
      <form className="pop rename" onSubmit={e=>{e.preventDefault();if(name.trim()&&link.send("rename",name.trim()))Name(null)}}>
        <div className="section-title"><h2>{tag(selected)} 点位名称</h2>
          <button type="button" aria-label="取消重命名" onClick={()=>Name(null)}><X/></button></div>
        <div><input aria-label="点位名称" maxLength={40} autoFocus onFocus={e=>e.target.select()} value={name} onChange={e=>Name(e.target.value)}/>
          <button className="accent" disabled={!name.trim()}>保存</button></div>
      </form>
    </div>}
  </div>
}

export function ObservationBoard({s,link,video,view,toggle}:Board&{video:boolean;view:boolean;toggle:()=>void}){
  const {obs}=s, sample=obs.sample, history=obs.history>=0;
  const [rest,Rest]=useState(false);
  const reference=rest?[0,-75,180,0,0,0]:s.pt.q;
  return <div className="watch-board">
    <div className="section-title"><h2>六轴观测 <small>只读</small></h2>
      {!!sample&&<button aria-label="切换对照基准" onClick={()=>Rest(!rest)}><RefreshCw/>{rest?"收纳角":"仿真目标"}</button>}</div>
    {sample?<div className="readings">
      <div><span>关节</span><span>实测 °</span><span>参考 °</span><span>偏差 °</span></div>
      {sample.q.map((q,i)=><div key={i} className={sample.limit_axes.includes(i+1)?"alert":""}>
        <b>J{i+1}</b><b>{q.toFixed(2)}</b><span>{reference[i].toFixed(1)}</span>
        <span>{q-reference[i]>0?"+":""}{(q-reference[i]).toFixed(2)}</span>
      </div>)}
    </div>:<div className="watch-empty"><Layers/>
      <b>{obs.phase==="stale"?"反馈过期，已隐藏实测姿态":obs.enabled?(phaseLabel[obs.phase]||"正在等待电脑反馈"):"请在电脑端连接六轴或双相机"}</b>
      <p>手机只读共享电脑的观测会话</p>
      {!obs.enabled&&<button className="accent" disabled={!obs.count} onClick={()=>link.send("history")}><History/>查看六轴记录 · {obs.count} 帧</button>}
    </div>}
    {sample&&<div className="read-meta">
      <span>{history?"历史 · "+sample.number+" 帧":(sample.temperature_c==null?"REF 温度未知":sample.temperature_c.toFixed(1)+" ℃")}</span>
      <span>{history?"当时":""}{sample.enabled?"已使能":"已失能"}</span>
      <span className={sample.fault?"alert":""}>{sample.fault?"故障 "+sample.fault:"无故障"}</span>
    </div>}
    {sample&&<div className="watch-actions">
      <button aria-pressed={obs.overlay} onClick={()=>link.send("overlay",!obs.overlay)}><Layers/>叠影</button>
      {history?<button onClick={()=>link.send("historyClose")}><X/>退出回放</button>:
        obs.mode==="dual"?<>
          <button aria-pressed={obs.sync} onClick={()=>link.send("sync",!obs.sync)}><Clock3/>同步</button>
          <button disabled={!video} aria-pressed={view} onClick={toggle}><Video/>{video?"双画面":"未分享"}</button></>:null}
    </div>}
  </div>
}

export function HistoryTransport({s,link}:Board){
  const {obs}=s;
  return <div className="history-transport">
    <button className="play" aria-label={obs.running?"暂停记录":"播放记录"} onClick={()=>link.send("historyPlay",!obs.running)}>
      {obs.running?<Pause fill="currentColor"/>:<Play fill="currentColor"/>}</button>
    <input type="range" min={0} max={obs.count-1} step={1} value={obs.history} aria-label="记录帧"
      style={{"--fill":100*obs.history/(obs.count-1)+"%"} as React.CSSProperties}
      onChange={e=>link.send("historySeek",undefined,+e.target.value)}/>
    <b>{obs.history+1} / {obs.count}</b>
  </div>
}
