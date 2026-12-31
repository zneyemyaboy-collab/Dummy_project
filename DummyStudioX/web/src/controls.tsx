import React,{useEffect,useRef,useState} from "react";
import {ChevronDown,Check,Plus,Undo2,ArrowDownToLine,GripVertical,RotateCcw,LockKeyhole,LockKeyholeOpen,
  Play,Pause,SkipBack,SkipForward,Repeat2,Activity,LoaderCircle,Clock3,ArrowUp,ArrowDown,Trash2,
  MousePointer2,Move3D,Rotate3D,Scan,Grid2X2,Layers3,Route,Box,Focus,CodeXml,Copy,Download,
  Timer,ChevronRight,Maximize,Minimize,Info,Grip,FolderOpen,FilePlus2,RefreshCw,AlertTriangle,SlidersHorizontal,Axis3d as Axes3d,Hand} from "lucide-react";
import {Waypoint,Tool,Model,Program,Plan,XYZ,Mode,Flags,ViewName,uiNames,crop,round,timeLabel,workPose,asPython,download} from "./model";
import {Jog,axisTitles,TraceGraph,TraceHint,PlotMode,type GraphType} from "./instruments";
import {Crosshair,ChevronsLeftRight,RotateCcw as Reset,ScanLine} from "lucide-react";

export function ToolButton({label,pressed,children,extra="",...props}:React.ButtonHTMLAttributes<HTMLButtonElement>&{label:string;pressed?:boolean;extra?:string}){
  return <button type="button" title={label} aria-label={label} aria-pressed={pressed} className={"icon-btn "+extra+(pressed?" on":"")} {...props}>{children}</button>
}

export function Numeric({value,change,min=-2000,max=2000,unit="",step=1,places=1,label,disabled=false}:{value:number;change:(v:number)=>void;min?:number;max?:number;unit?:string;step?:number;places?:number;label:string;disabled?:boolean}){
  const [raw,rawSet]=useState<string|null>(null);
  const skip=useRef(false);
  const display=(Math.abs(value)<.5*10**-places?0:value).toFixed(places);
  function commit(v:string){
    const n=Number(v.trim());
    if(!skip.current&&v.trim()!==""&&Number.isFinite(n)&&v!==display)change(crop(n,min,max));
    rawSet(null);skip.current=false;
  }
  return <label className="num" style={{"--characters":(raw??display).length} as React.CSSProperties}>
    <input inputMode="decimal" role="spinbutton" autoComplete="off" aria-label={label} disabled={disabled}
      aria-valuemin={min} aria-valuemax={max} aria-valuenow={round(value,places)} value={raw??display}
      onChange={e=>rawSet(e.target.value)} onFocus={e=>{rawSet(display);e.currentTarget.select()}}
      onBlur={e=>commit(e.target.value)} onKeyDown={e=>{
        if(e.key==="Escape"){skip.current=true;e.currentTarget.blur()}
        if(e.key==="Enter")e.currentTarget.blur();
        if(["ArrowUp","ArrowDown"].includes(e.key)){
          e.preventDefault();
          const v=Number(raw??display),x=Number.isFinite(v)?v:value;
          const next=round(crop(x+(e.key==="ArrowUp"?1:-1)*(e.shiftKey?.1:step),min,max),4);
          rawSet(next.toFixed(places));change(next);
        }
      }}/>
    {unit&&<span>{unit}</span>}
  </label>
}

export function Slider({value,min,max,step=.1,onChange,label,active=false,disabled=false,focus,jog}:{value:number;min:number;max:number;step?:number;onChange:(n:number)=>void;label:string;active?:boolean;disabled?:boolean;focus?:()=>void;jog?:number}){
  const v=(crop(value,min,max)-min)/(max-min)*100;
  const zero=min<0&&max>0?-min/(max-min)*100:0;
  const input=useRef<HTMLInputElement>(null);
  const tick=useRef({value,min,max,onChange,focus,disabled,jog});
  tick.current={value,min,max,onChange,focus,disabled,jog};
  useEffect(()=>{
    const el=input.current!;
    const wheel=(e:WheelEvent)=>{
      const c=tick.current;
      if(c.disabled||!c.jog||!e.deltaY||e.ctrlKey||document.activeElement!==el&&!e.shiftKey)return;
      e.preventDefault();
      c.focus?.();
      c.onChange(round(crop(c.value-Math.sign(e.deltaY)*(e.shiftKey?.1:c.jog),c.min,c.max),2));
    };
    el.addEventListener("wheel",wheel,{passive:false});
    return ()=>el.removeEventListener("wheel",wheel);
  },[]);
  return <div className={"range"+(active?" focus":"")} style={{"--value":v+"%","--start":Math.min(v,zero)+"%","--end":Math.max(zero,v)+"%","--zero":zero+"%"} as React.CSSProperties}>
    <div className="groove"><i/><b/><span/></div>
    <input ref={input} aria-label={label} title={min+" ~ "+max+(jog?" · Shift + 滚轮精调":"")} disabled={disabled} type="range" min={min} max={max} step={step} value={value} onFocus={focus} onPointerDown={focus} onKeyDown={e=>{
      if(!jog||!["ArrowUp","ArrowRight","ArrowDown","ArrowLeft"].includes(e.key))return;
      e.preventDefault();e.stopPropagation();
      onChange(round(crop(value+(["ArrowUp","ArrowRight"].includes(e.key)?1:-1)*(e.shiftKey?.1:jog),min,max),2))
    }} onChange={e=>onChange(Number(e.currentTarget.value))}/>
  </div>
}

export function Triple({v,onChange,rotation=false,readOnly=false,label="",min,max}:{v:number[];onChange:(w:number[])=>void;rotation?:boolean;readOnly?:boolean;label?:string;min?:number;max?:number}){
  return <div className={"triple"+(readOnly?" read":"")}>
    {v.map((n,i)=>{
      const axis=(rotation?"R":"")+"XYZ"[i];
      return <div key={axis} className={"coordinate dim"+i}>
        <span>{axis}</span>
        {readOnly?<strong>{(Math.abs(n)<.05?0:n).toFixed(1)}</strong>:<Numeric label={label+axis}
          min={min??(rotation?-360:-2000)} max={max??(rotation?360:2000)} value={n} change={a=>onChange(v.map((b,j)=>j===i?a:b))}/>}
      </div>
    })}
  </div>
}

export function PoseControl({model,point,change,tool,setTool,pose,mode,setMode,solve,hot,setHot,lock,setLock,busy,collision,draft,updatePoint,record,restore,selected,notice,pin,pinned,increment,setIncrement}:
 {model:Model;point:Waypoint;change:(p:Waypoint)=>void;tool:Tool;setTool:(v:Tool)=>void;pose:XYZ;mode:Mode;setMode:(v:Mode)=>void;solve:(p:number[],r:number[]|null)=>void;hot:number;setHot:(v:number)=>void;lock:boolean;setLock:(v:boolean)=>void;busy:boolean;collision:string[]|null;draft:boolean;updatePoint:()=>void;record:()=>void;restore:()=>void;selected:number;notice:string;pin:(i:number)=>void;pinned:number;increment:number;setIncrement:(v:number)=>void}){
  const [presets,show]=useState(false);
  const joint=(i:number,value:number)=>{pin(i);change({...point,q:point.q.map((q,k)=>i===k?value:q)})};
  const preset=(q:number[])=>{pin(-1);change({...point,q:[...q],gap:25});show(false)};
  const end=mode!=="select";
  const presetNames:[string,number[]][]=[["工作位",workPose],["原点 · Home",model.presets.home],["收纳位 · Resting",model.presets.resting],["观察位",model.presets.observation]];
  return <>
    <div className="top-inspector">
      <div className="row title-row"><h2>姿态控制{draft&&<span className="draft-flag" title="记录或更新点位后可预演">已修改</span>}</h2><div className="row slim">
        <ToolButton label="恢复所选点位" onClick={restore} disabled={!draft}><Undo2/></ToolButton>
        <div className="relative">
          <button className="text-btn preset" aria-expanded={presets} onClick={()=>show(!presets)}>预设姿态 <ChevronDown/></button>
          {presets&&<><button aria-label="收起菜单" className="outside" onClick={()=>show(false)}/><div className="menu right">
            {presetNames.map(([label,q])=><button key={label} onClick={()=>preset(q)}>{label}{point.q.every((x,i)=>Math.abs(q[i]-x)<.005)&&<Check/>}</button>)}
          </div></>}
        </div>
      </div></div>
      <div className="seg">
        <button className={!end?"selected":""} onClick={()=>setMode("select")}><SlidersHorizontal/> 关节</button>
        <button className={end?"selected":""} onClick={()=>setMode("translate")}><Axes3d/> 末端</button>
      </div>
    </div>
    <div className="inscroll">
      {!end?<div className="joints">
        <div className="step-size"><span>微调步长</span>
          <div className="step-options">{[.1,1,5].map(n=><button key={n} aria-label={"步长 "+n+" 度"} aria-pressed={n===increment} onClick={()=>setIncrement(n)}>{n}°</button>)}</div>
        </div>
        {point.q.map((v,i)=>{
          const [min,max]=model.limits[i],key="J"+(i+1);
          const jog=(sign:number,fine:boolean)=>joint(i,round(crop(v+sign*(fine?.1:increment),min,max),1));
          const edge=Math.min(v-min,max-v)<1.001;
          return <div className={"joint"+(hot===i?" active":"")+(pinned===i?" pinned":"")+(edge?" edge":"")} key={key} onMouseEnter={()=>setHot(i)} onMouseLeave={()=>setHot(-1)}>
            <button className="jname" aria-pressed={pinned===i} onClick={()=>pin(pinned===i?-1:i)} onDoubleClick={()=>joint(i,model.presets.home[i])}
              title={axisTitles[i]+" · 点击选轴，双击恢复至 "+model.presets.home[i]+"°"}>{key}</button>
            <Slider value={v} min={min} max={max} label={key+" 滑杆"} onChange={n=>joint(i,n)} active={hot===i} focus={()=>pin(i)} jog={increment}/>
            <div className="stepper">
              <Jog name={key} direction={-1} disabled={busy||v<=min} onJog={jog}/>
              <Numeric value={v} min={min} max={max} step={increment} label={key+" 角度"} unit="°" change={n=>joint(i,n)}/>
              <Jog name={key} direction={1} disabled={busy||v>=max} onJog={jog}/>
            </div>
          </div>
        })}
      </div>:<div className="cartesian">
        <div className="row title-row"><h3>末端位姿</h3>
          <select aria-label="控制点" value={tool} onChange={e=>setTool(e.target.value as Tool)}><option value="gripper_center">夹爪中心</option><option value="tcp">法兰中心</option></select></div>
        <div className="row title-row micro">位置 <span>mm</span></div>
        <Triple v={pose.xyz} onChange={v=>solve(v,lock?pose.rpy:null)} label="目标位置"/>
        <div className="row title-row micro">姿态 <span>°</span></div>
        <Triple rotation v={pose.rpy} onChange={v=>solve(pose.xyz,v)} label="目标姿态"/>
        <button className={"inline-toggle"+(lock?" active":"")} aria-pressed={lock} onClick={()=>setLock(!lock)}>{lock?<LockKeyhole/>:<LockKeyholeOpen/>} 平移时锁定姿态 <i/></button>
        <div className="pose-mode row">
          <button className={mode==="translate"?"active":""} onClick={()=>setMode("translate")}><Move3D/> 平移</button>
          <button className={mode==="rotate"?"active":""} onClick={()=>setMode("rotate")}><Rotate3D/> 旋转</button>
        </div>
      </div>}
      <div className="grip-row">
        <div className="row title-row"><h3>夹爪开口</h3><div className="row slim jaws">
          <button onClick={()=>change({...point,gap:0})}>闭合</button><span className="divider"/>
          <button onClick={()=>change({...point,gap:55})}>张开</button></div></div>
        <div className="gap-control">
          <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.7" strokeLinecap="round" strokeLinejoin="round"><path d="M9 3h6v4H9zM8 6 4 10v8h3v-6M16 6l4 4v8h-3v-6M10 16h4"/></svg>
          <Slider value={point.gap} min={0} max={60} step={.5} label="夹爪开口滑杆" focus={()=>pin(-1)} onChange={v=>change({...point,gap:v})}/>
          <div className="stepper">
            <Jog name="开口" direction={-1} disabled={busy||point.gap<=0} onJog={(_,fine)=>change({...point,gap:round(crop(point.gap-(fine?.1:1),0,60),1)})}/>
            <Numeric label="夹爪开口" unit="mm" places={1} value={point.gap} min={0} max={60} change={v=>change({...point,gap:v})}/>
            <Jog name="开口" direction={1} disabled={busy||point.gap>=60} onJog={(_,fine)=>change({...point,gap:round(crop(point.gap+(fine?.1:1),0,60),1)})}/>
          </div>
        </div>
      </div>
      {!end?<div className="values">
        <div className="row title-row"><h3>末端位姿</h3>
          <button className="text-btn compact" title="切换参考点" onClick={()=>setTool(tool==="tcp"?"gripper_center":"tcp")}>{uiNames[tool]}<RefreshCw/></button>
        </div>
        <div className="units-row"><Triple readOnly v={pose.xyz} onChange={()=>{}}/><small>mm</small></div>
        <div className="units-row"><Triple readOnly rotation v={pose.rpy} onChange={()=>{}}/><small>°</small></div>
      </div>:<div className="values"><h3>关节角度 <small>°</small></h3><div className="angles-grid">{point.q.map((v,i)=><div key={i}>J{i+1} <span>{v.toFixed(1)}</span></div>)}</div></div>}
    </div>
    <div className="action-foot">
      {collision?<div className="danger"><AlertTriangle/>{collision.join(" 与 ")}的包络重叠</div>:notice?<div className="danger"><Info/>{notice}</div>:null}
      <div className="row">
        {draft&&selected>=0?<button className="secondary" onClick={updatePoint} disabled={busy||!!collision} title="以当前姿态覆盖所选点位"><ArrowDownToLine/>更新 P{String(selected+1).padStart(2,"0")}</button>:null}
        <button className="primary" onClick={record} disabled={busy||!!collision}><Plus/>记录点位{!draft&&<kbd>R</kbd>}</button>
      </div>
    </div>
  </>
}

export function Timeline({p,plan,t,playing,loop,rate,setRate,toggle,repeat,step,seek,pick,selected,planning,replan,changeEngine,error,dirty,edit}:
 {p:Program;plan:Plan|null;t:number;playing:boolean;loop:boolean;rate:number;setRate:(n:number)=>void;toggle:()=>void;repeat:()=>void;step:(n:number)=>void;seek:(t:number)=>void;pick:(n:number)=>void;selected:number;planning:boolean;replan:()=>void;changeEngine:(v:"local"|"moveit")=>void;error:string;dirty:boolean;edit:()=>void}){
  const last=plan?plan.marks[plan.marks.length-1]:0;
  const progress=last?t/last:0;
  const marks=plan?plan.marks.map(m=>m/(last||1)):p.points.map((_,i)=>i/Math.max(1,p.points.length-1));
  const track=useRef<HTMLDivElement>(null);
  const [trackWidth,TrackWidth]=useState(880);
  useEffect(()=>{
    const el=track.current;
    if(!el)return;
    const resize=new ResizeObserver(entries=>TrackWidth(Math.round(entries[0].contentRect.width)));
    resize.observe(el);return ()=>resize.disconnect()
  },[]);
  const labels=React.useMemo(()=>{
    const positions=plan?plan.marks.map(a=>a/(last||1)):p.points.map((_,i)=>i/Math.max(1,p.points.length-1));
    const occupied:number[][]=[];
    const result=Array.from({length:positions.length},()=>0);
    for(const i of new Set([selected,0,positions.length-1,...positions.map((_,n)=>n)])){
      if(i<0||i>=positions.length)continue;
      for(const width of [trackWidth>=630&&positions.length<=7?Math.min(116,34+12*p.points[i].name.length):0,25]){
        if(!width)continue;
        const a=positions[i]*trackWidth-(i===0?0:i===positions.length-1?width:width/2);
        if(a< -7||a+width>trackWidth+7||occupied.some(([l,r])=>a<r+9&&a+width>l-9))continue;
        result[i]=width===25?1:2;occupied.push([a,a+width]);break
      }
    }
    return result;
  },[p,plan,last,trackWidth,selected]);
  const [graph,Graph]=useState<GraphType>("velocity");
  const [hover,Hover]=useState<number|null>(null);
  const ticking=[.05,.1,.2,.25,.5,1,2,5,10,20,30,60,120,300,600,1800].find(i=>last/i<=9)??3600;
  function handleScrub(x:number){
    if(!track.current||!plan)return;
    const r=track.current.getBoundingClientRect();
    seek(crop((x-r.left)/r.width,0,1)*last);
  }
  return <section className="timeline">
    <div className="transport">
      <div className="row tl-name"><button className="text-btn" onClick={edit} title="打开示教点位列表"><Route/><b>轨迹预演</b><span className="count">{p.points.length}</span></button>
        <select className="engine" value={p.engine} aria-label="轨迹算法" onChange={e=>changeEngine(e.target.value as Program["engine"])}>
          <option value="local">本地插值</option><option value="moveit">{plan?.recorded?"MoveIt 回放":"MoveIt 2"}</option>
        </select>
        <PlotMode value={graph} change={Graph}/>
      </div>
      <div className="row playback">
        <ToolButton label="上一点位" onClick={()=>step(-1)}><SkipBack fill="currentColor"/></ToolButton>
        <button className="play" aria-label={playing?"暂停":"播放"} title="播放 / 暂停 · 空格" disabled={planning||p.points.length<2} onClick={toggle}>{planning?<LoaderCircle className="spin"/>:playing?<Pause fill="currentColor"/>:<Play fill="currentColor"/>}</button>
        <ToolButton label="下一点位" onClick={()=>step(1)}><SkipForward fill="currentColor"/></ToolButton>
      </div>
      <div className="row timing">
        <ToolButton label="循环预演" pressed={loop} onClick={repeat}><Repeat2/></ToolButton>
        <select value={rate} aria-label="播放倍速" onChange={e=>setRate(+e.target.value)}>{[.25,.5,1,1.5,2,4].map(x=><option key={x} value={x}>{x}×</option>)}</select>
        <div className="timecode"><b>{timeLabel(t)}</b> <i>/</i> {timeLabel(last)}</div>
      </div>
    </div>
    {(error||(!plan&&!planning&&!dirty))&&<div className={"tl-message "+(error?"error":"")}>
      {error?<AlertTriangle/>:<Info/>}
      <span>{error||(p.points.length<2?"再记录一个点位，即可生成轨迹":p.engine==="moveit"?"按当前点位请求 MoveIt 2 规划":"正在准备本地预演")}</span>
      {p.points.length>1&&!dirty&&<button onClick={replan} disabled={planning}>{planning?"规划中":p.engine==="moveit"?"开始规划":"重新计算"}</button>}
    </div>}
    <div className={"track"+(marks.length>7?" dense":"")} ref={track} onPointerDown={e=>{
      if(e.button!==0||!plan)return;
      e.currentTarget.setPointerCapture(e.pointerId);handleScrub(e.clientX);
    }} onPointerMove={e=>{
      if(e.currentTarget.hasPointerCapture(e.pointerId))handleScrub(e.clientX);
      const r=e.currentTarget.getBoundingClientRect();Hover(crop((e.clientX-r.left)/r.width,0,1))
    }} onPointerLeave={()=>Hover(null)} onPointerCancel={()=>Hover(null)} role="slider"
      tabIndex={0} aria-label="轨迹时间" aria-valuemin={0} aria-valuemax={last} aria-valuenow={t} onKeyDown={e=>{
        if(e.key==="ArrowRight"||e.key==="ArrowLeft"){e.stopPropagation();seek(crop(t+(e.key==="ArrowRight"?.05:-.05),0,last))}
      }}>
      <div className="ticks">{last>0&&Array.from({length:Math.max(1,Math.ceil(last/ticking*5))},(_,i)=>{
        const pos=i*ticking*.2;
        if(pos/last>.986)return null;
        return <span key={i} style={{left:pos/last*100+"%"}} className={i%5===0?"main-tick":""}>{i%5===0?<em>{round(pos,2)}s</em>:null}</span>
      })}</div>
      {plan&&graph!=="off"&&<TraceGraph plan={plan} type={graph}/>}
      {plan&&hover!==null&&<><div className="scrub-hair" style={{left:hover*100+"%"}}/><TraceHint plan={plan} type={graph} time={hover*last} left={hover}/></>}
      <div className="rail"><div style={{width:progress*100+"%"}}/></div>
      {marks.map((m,i)=>{
        const near=labels[i]===0;
        return <button key={i} className={"knot"+(selected===i?" active":"")+(i===0?" first":i===marks.length-1?" last":"")+(near?" tight":"")}
          aria-label={"跳到点位 "+(i+1)} title={"P"+(i+1)+" · "+p.points[i]?.name} style={{left:m*100+"%"}}
          onPointerDown={e=>e.stopPropagation()} onClick={()=>pick(i)}><i/>{!near&&<span>P{String(i+1).padStart(2,"0")}{labels[i]===2&&<b>{p.points[i]?.name}</b>}</span>}</button>
      })}
      {last>0&&<div className="cursor" style={{left:progress*100+"%"}}><i/></div>}
    </div>
  </section>
}
