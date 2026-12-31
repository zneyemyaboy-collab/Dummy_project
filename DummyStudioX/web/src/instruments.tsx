import React,{memo,useEffect,useMemo,useRef,useState} from "react";
import {Check,ChevronDown,Plus,Minus,RotateCcw,MousePointer2,Target,Waypoints,ChartSpline,ShieldCheck,TriangleAlert,PanelsTopLeft,ScanLine} from "lucide-react";
import {crop,round,Plan,Program,Waypoint,timeLabel,Tool,uiNames,atTime} from "./model";

export type Theme="night"|"day";
const THEME_KEY="dummy.studio.x.theme";
export function initialTheme():Theme{
  try{return localStorage.getItem(THEME_KEY)==="day"?"day":"night"}catch{return "night"}
}
export function applyTheme(t:Theme){
  document.documentElement.dataset.theme=t;
  document.title=t==="night"?"Dummy Studio X":"Dummy Studio X · 亮色";
  try{localStorage.setItem(THEME_KEY,t)}catch{}
}
export const axisTitles=["底座回转","肩部俯仰","肘部俯仰","前臂旋转","腕部俯仰","法兰旋转"];

export function Jog({direction,name,onJog,disabled=false}:{direction:number;name:string;onJog:(sign:number,fine:boolean)=>void;disabled?:boolean}){
  const timer=useRef(0);
  const fn=useRef(onJog);fn.current=onJog;
  const holding=useRef(false);
  const fine=useRef(false);
  const halt=()=>{window.clearTimeout(timer.current);holding.current=false};
  useEffect(()=>{
    window.addEventListener("blur",halt);document.addEventListener("visibilitychange",halt);
    return ()=>{halt();window.removeEventListener("blur",halt);document.removeEventListener("visibilitychange",halt)}
  },[]);
  useEffect(()=>{if(disabled)halt()},[disabled]);
  function start(e:React.PointerEvent<HTMLButtonElement>){
    if(disabled||e.button!==0)return;
    e.preventDefault();
    const input=document.activeElement;
    if(input instanceof HTMLInputElement)input.blur();
    e.currentTarget.setPointerCapture(e.pointerId);
    halt();holding.current=true;fine.current=e.shiftKey;
    fn.current(direction,fine.current);
    const repeat=()=>{
      if(!holding.current)return;
      fn.current(direction,fine.current);
      timer.current=window.setTimeout(repeat,85);
    };
    timer.current=window.setTimeout(repeat,345);
  }
  const label=name+(direction>0?" 增加":" 减少");
  return <button className="jog" type="button" aria-label={label} title={label+" · 长按连续微调"} disabled={disabled}
    onPointerDown={start} onPointerUp={halt} onLostPointerCapture={halt} onPointerCancel={halt} onContextMenu={e=>e.preventDefault()}
    onClick={e=>{if(e.detail===0)fn.current(direction,e.shiftKey)}}>
    {direction===1?<Plus/>:<Minus/>}
  </button>
}

function point(deg:number,r:number){
  const t=(deg-90)*Math.PI/180;
  return [Number((100+r*Math.cos(t)).toFixed(2)),Number((100+r*Math.sin(t)).toFixed(2))];
}
function arc(start:number,end:number,r:number){
  const [ax,ay]=point(start,r),[bx,by]=point(end,r);
  return "M"+ax+" "+ay+" A"+r+" "+r+" 0 "+(Math.abs(end-start)>180?1:0)+" "+(end>start?1:0)+" "+bx+" "+by
}
const tickMarks=Array.from({length:61},(_,i)=>{
  const deg=-150+i*5;
  const [x,y]=point(deg,73),[a,b]=point(deg,i%6===0?84:i%3===0?81:77);
  return <line key={i} x1={x} y1={y} x2={a} y2={b} strokeWidth={i%6===0?1.8:1} opacity={i%6===0?.93:.55}/>
});

export function JointDial({i,range,value,change,restore,pin,done}:{i:number;range:number[];value:number;change:(q:number)=>void;restore:()=>void;pin:()=>void;done:()=>void}){
  const [low,high]=range;
  const start=useRef<{pointer:number;angle:number;x:number;y:number;last:number;raw:number}|null>(null);
  const [active,Active]=useState(false);
  const changeFn=useRef(change);changeFn.current=change;
  const position=crop((value-low)/(high-low),0,1);
  const a=position*300-150;
  const origin=crop((0-low)/(high-low),0,1)*300-150;
  const [bx,by]=point(a,68);
  const color=position<.012||position>.988?"var(--amber)":"var(--signal)";
  const angle=(x:number,y:number)=>Math.atan2(y,x)*180/Math.PI;
  function begin(e:React.PointerEvent<SVGCircleElement>){
    if(e.button!==0||start.current)return;
    e.preventDefault();e.stopPropagation();
    const rect=e.currentTarget.ownerSVGElement!.getBoundingClientRect();
    const x=rect.x+rect.width/2,y=rect.y+rect.height/2;
    e.currentTarget.setPointerCapture(e.pointerId);
    start.current={pointer:e.pointerId,angle:value,x,y,last:angle(e.clientX-x,e.clientY-y),raw:value};
    Active(true);pin()
  }
  function motion(e:React.PointerEvent<SVGCircleElement>){
    const s=start.current;
    if(!s||s.pointer!==e.pointerId||Math.hypot(e.clientX-s.x,e.clientY-s.y)<12)return;
    const now=angle(e.clientX-s.x,e.clientY-s.y);
    const delta=((now-s.last+540)%360)-180;
    s.raw=crop(s.raw+delta*(high-low)/300*(e.shiftKey?.1:1),low,high);
    s.last=now;
    const step=e.ctrlKey||e.metaKey?5:.1;
    changeFn.current(round(crop(Math.round(s.raw/step)*step,low,high),1));
  }
  function end(){start.current=null;Active(false)}
  function keys(e:React.KeyboardEvent){
    if(e.key==="Escape"){if(start.current)change(start.current.angle);end();done();return}
    if(e.key==="Home"){restore();return}
    const dir=e.key==="ArrowRight"||e.key==="ArrowUp"?1:e.key==="ArrowLeft"||e.key==="ArrowDown"?-1:0;
    if(dir){
      e.preventDefault();e.stopPropagation();pin();
      change(round(crop(value+dir*(e.shiftKey?.1:e.ctrlKey?5:1),low,high),1))
    }
  }
  return <div className={"joint-dial"+(active?" dragging":"")} style={{"--dial":color} as React.CSSProperties}>
    <svg viewBox="0 0 200 200" className="dial-svg" role="slider" aria-label={"J"+(i+1)+" 环形调节"} tabIndex={0}
      aria-valuemin={low} aria-valuemax={high} aria-valuenow={round(value,1)} onKeyDown={keys}>
      <circle cx="100" cy="100" r="74" strokeWidth="27" stroke="var(--dial-shadow)" fill="none"/>
      <circle cx="100" cy="100" r="88" stroke="var(--dial)" strokeOpacity=".35" fill="none"/>
      <g stroke="var(--dial)">{tickMarks}</g>
      <path d={arc(-150,150,68)} stroke="var(--dial)" opacity=".23" fill="none" strokeWidth="3.5" strokeLinecap="round"/>
      <path d={arc(origin,a,68)} stroke="var(--dial)" strokeWidth="4" fill="none" strokeLinecap="round" />
      <circle cx={bx} cy={by} r="9" fill="var(--dial)" opacity=".23"/>
      <circle cx={bx} cy={by} r="5" fill="var(--dial)" stroke="#fff" strokeWidth="1.5"/>
      <circle cx="100" cy="100" r="73" className="dial-dragger" stroke="transparent" fill="none" strokeWidth="42"
       onPointerDown={begin} onPointerMove={motion} onPointerUp={end} onLostPointerCapture={end} onPointerCancel={end}/>
    </svg>
    <div className="dial-badge"><b>J{i+1}</b><strong>{value.toFixed(1)}°</strong>
      <button onClick={restore} title="恢复此轴的原点角度" aria-label="恢复此轴的原点角度"><RotateCcw/></button></div>
  </div>
}

export function ToolReadout({tool,height,active,change}:{tool:Tool;height:number;active:boolean;change:()=>void}){
  return <div className={"tool-callout"+(active?"":" suppressed")}>
    <i className="sight"/><svg viewBox="0 0 66 29"><path d="M1 28 30 1 H66"/></svg>
    <button className="callout-text" onClick={change} title="切换到末端平移" aria-label="进入末端控制"><strong>{tool==="tcp"?"TCP":uiNames[tool]}</strong>
      <span><em>Z</em>{height.toFixed(1)} <small>mm</small></span>
    </button>
  </div>
}

export type GraphType="velocity"|"joint"|"off";
const optics=["#48bcff","#50dcba","#eca55e","#b399ff","#ea879d","#9aaccb"];
export function motionData(plan:Plan){
  const last=plan.rows[plan.rows.length-1][0];
  const times=plan.rows;
  const speeds=times.map((p,i)=>{
    const left=times[i===0?0:i-1],right=times[i===times.length-1?i:i+1];
    return Math.max(...left.slice(1,7).map((v,j)=>Math.abs(right[j+1]-v)/(right[0]-left[0]||1)));
  });
  const peak=Math.max(1,...speeds);
  const step=Math.max(1,Math.floor(times.length/1500));
  const make=(fn:(v:number[],i:number)=>number)=>{
    const pts=[];
    for(let k=0;k<times.length;k++){
      if(k%step&&k!==times.length-1)continue;
      const x=(1000*times[k][0]/last).toFixed(2),y=fn(times[k],k).toFixed(2);
      pts.push(x+" "+y);
    }
    return "M"+pts.join("L");
  };
  const v=make((p,i)=>97-90*speeds[i]/peak);
  const joints=Array.from({length:6},(_,j)=>{
    const data=times.map(r=>r[j+1]),min=Math.min(...data),max=Math.max(...data);
    const line=make(p=>max-min<.005?50:91-82*(p[j+1]-min)/(max-min));
    return {line,enabled:max-min>=.005}
  });
  return {v,joints,peak,speeds};
}
export const TraceGraph=memo(function TraceGraph({plan,type}:{plan:Plan;type:GraphType}){
  const d=useMemo(()=>motionData(plan),[plan]);
  return <svg className="trace" aria-hidden="true" viewBox="0 0 1000 100" preserveAspectRatio="none">
    <defs>
      <linearGradient id="trace-blue" x2="0" y2="1" gradientUnits="objectBoundingBox">
        <stop stopColor="currentColor" stopOpacity=".23"/><stop offset="1" stopColor="currentColor" stopOpacity=".03"/>
      </linearGradient>
    </defs>
    {type==="velocity"?<>
      <path d={d.v+"L1000 100H0Z"} fill="url(#trace-blue)"/>
      <path d={d.v} stroke="currentColor" fill="none" vectorEffect="non-scaling-stroke" strokeWidth="1.35"/>
    </>:type==="joint"?d.joints.map((j,i)=>j.enabled&&<path key={i} d={j.line} stroke={optics[i]} fill="none" vectorEffect="non-scaling-stroke" strokeWidth="1.15"/>):null}
  </svg>
});

export function PlotMode({value,change}:{value:GraphType;change:(v:GraphType)=>void}){
  const [open,Open]=useState(false);
  return <div className="relative graph-choice">
    <button className="graph-trigger" onClick={()=>Open(!open)} title={value==="joint"?"六轴按各自活动范围显示，悬停读角度":value==="velocity"?"当前时刻六个轴中最高的角速度":"切换曲线"} aria-label="切换曲线" aria-expanded={open}>
      <ChartSpline/>{value==="velocity"?"速度":value==="joint"?"关节":"曲线"}<ChevronDown/>
    </button>
    {open&&<><button className="outside" aria-label="关闭曲线菜单" onClick={()=>Open(false)}/>
      <div className="menu graph-menu">
        {([["velocity","最大轴速"],["joint","六轴角度"],["off","隐藏曲线"]] as const).map(([v,n])=>
          <button key={v} onClick={()=>{Open(false);change(v)}}>{n}{v===value&&<Check/>}</button>)}
      </div></>}
  </div>
}

export function TraceHint({plan,time,left,type}:{plan:Plan;time:number;left:number;type:GraphType}){
  const d=useMemo(()=>motionData(plan),[plan]);
  const i=Math.max(1,plan.rows.findIndex(r=>r[0]>=time));
  const p=plan.rows[i-1],q=plan.rows[i],part=crop((time-p[0])/(q[0]-p[0]),0,1);
  const speed=d.speeds[i-1]*(1-part)+d.speeds[i]*part;
  return <div className={"trace-hint"+(left<.13?" start":left>.87?" end":"")} style={{left:left*100+"%"}}>
    <b>{timeLabel(time)}</b>
    {type==="velocity"&&<span>{speed.toFixed(1)}°/s</span>}
    {type==="joint"&&<div>{atTime(plan,time).q.map((v,k)=>
      <span key={k} style={{color:optics[k]}}>J{k+1}　{v.toFixed(1)}°</span>)}</div>}
  </div>
}
