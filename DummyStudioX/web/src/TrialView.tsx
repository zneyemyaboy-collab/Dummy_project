import React,{useMemo,useRef,useState} from "react";
import {Activity,ArrowLeftToLine,ChartLine,ChevronDown,ChevronLeft,ChevronRight,Download,Eye,EyeOff,
  LockKeyhole,Pause,Play,RotateCcw,Square,Timer,TriangleAlert,FileDown,MoveRight,ScanLine,ClipboardCheck} from "lucide-react";
import {Trial,phases,indexAt} from "./trial";
import {crop} from "./model";

const fixed=(v:number,n=2)=>Number.isFinite(v)?v.toFixed(n):"—";
const phaseNames=["待命","准备","J2 / J3 收紧","六轴接续","到位复核","保持"];
const variantNames={default:"时间集成",recent:"近期加权",direct:"最新预测"};
const names=["J1","J2","J3","J4","J5","J6"];
const pos=(t:number,duration:number)=>100*crop(t/(duration||1),0,1)+"%";
const pColor=(v:number,peak:number)=>v>.82*peak?"var(--amber)":v>.48*peak?"var(--signal)":"var(--good)";
function PlaneMap({t}:{t:Trial}){
  const [mark,highlight]=useState(-1);
  const plane=t.store.plane;
  const fr=plane?.frames[t.frameId];
  if(!fr||!plane)return null;
  const chosen=fr.marks.find(m=>m[0]===mark)||fr.marks.reduce((a,b)=>a[3]>b[3]?a:b);
  return <div className="plane-lab">
    <div className="plane-title"><strong><ScanLine/>顶视验证帧 {String(t.frameId+1).padStart(2,"0")}</strong><span>640 × 480 px　/　标记中心分布</span></div>
    <svg viewBox="-30 -20 695 530" aria-label="存档图像中的标记中心与平面残差">
      <defs><pattern id="plane-mesh" width="40" height="40" patternUnits="userSpaceOnUse">
        <path d="M0 40V0H40" stroke="var(--stroke)" fill="none" strokeWidth=".8"/></pattern></defs>
      <rect width="640" height="480" fill="var(--field)" stroke="var(--stroke)"/>
      <rect width="640" height="480" fill="url(#plane-mesh)"/>
      {[0,160,320,480,640].map(n=><text key={n} x={n} y="501" textAnchor="middle">{n}</text>)}
      {[0,120,240,360,480].map(n=><text key={n} x="-8" y={n+4} textAnchor="end">{n}</text>)}
      <path d="M0 15V0H15M625 0H640V15M640 465V480H625M15 480H0V465" stroke="var(--signal)" strokeWidth="2" fill="none"/>
      {fr.marks.map(([id,x,y,r])=>{
        const color=pColor(r,plane.peak);
        return <g key={id} transform={"translate("+x+","+y+")"} role="button" tabIndex={0} aria-label={"标记 "+id}
          onClick={()=>highlight(id)} onMouseEnter={()=>highlight(id)} onFocus={()=>highlight(id)}>
          <title>{"ID "+id+" · "+fixed(r,4)+" mm"}</title>
          <circle r="24" fill={color} opacity={chosen[0]===id?.25:.06}/>
          <circle r={6+r/plane.peak*10} stroke={color} fill={color} fillOpacity=".16" strokeWidth="1.6"/>
          <text y="4" fill="var(--ink)" textAnchor="middle">{id}</text>
          {chosen[0]===id&&<circle r="23" fill="none" stroke={color} strokeWidth="1.8" strokeDasharray="5 3"/>}
        </g>
      })}
    </svg>
    <div className="plane-coords"><b>ID {chosen[0]}</b><span>u {fixed(chosen[1],1)}　v {fixed(chosen[2],1)} px</span>
      <strong style={{color:pColor(chosen[3],plane.peak)}}>{fixed(chosen[3],4)} mm</strong></div>
  </div>
}
export function TrialHud({t,full,zoom,toggleZoom}:{t:Trial;full:boolean;zoom:boolean;toggleZoom:()=>void}){
  const s=t.state,r=t.row,g=t.grasp;
  const alert=t.kind==="report"&&t.at;
  const title=t.kind==="report"?t.report?.ok?"预检通过":alert?(t.hit?.axis?"J"+t.hit.axis+" · ":"")+t.hit?.label:"路径预检":
    t.kind==="grasp"&&r?g?.stages[r[24]]:t.kind==="recovery"&&r?phaseNames[r[15]]:t.kind==="policy"?"ACT · "+variantNames[t.variant]:
    t.kind==="twin"&&s?t.review?"记录回放":phases[s.phase]:"顶视复核";
  return <>
    {t.kind==="plane"&&<PlaneMap t={t}/>}
    {t.kind==="report"&&<button className="bench-closeup" onClick={()=>void t.check()}><ClipboardCheck/>一键自检</button>}
    {t.kind==="grasp"&&<button className="bench-closeup" aria-pressed={zoom} onClick={toggleZoom}><ScanLine/>{zoom?"整机视角":"抓取特写"}</button>}
    <button className="bench-tag" title="查看历史姿态与回位限制" aria-label="真机前复核" disabled={!t.gate||t.running} onClick={()=>t.openReview(true)}>
      <LockKeyhole/>真机隔离<span/><b>{t.kind==="twin"?"REF 虚拟台架":t.kind==="grasp"?"MuJoCo":t.kind==="policy"?"ACT 离线":t.kind==="plane"?"存档复核":t.kind==="report"?"REF 预检":"REF 记录"}</b><ChevronRight/></button>
    {t.kind!=="plane"&&<>
      <div className={"bench-callout"+(alert||s?.phase==="fault"&&t.kind==="twin"?" warn":"")}>
        <span>{alert?<TriangleAlert/>:<Activity/>}{title}</span>
        {t.kind==="report"&&t.hit&&alert?<b>{fixed(t.clock,3)} s</b>:
         t.kind==="grasp"&&r?<b>方块 Z {fixed(r[17],1)} mm</b>:
         r&&t.kind!=="report"&&<b>Δ {names[t.axis]}　{fixed(r[7+t.axis]-r[1+t.axis],3)}°</b>}
      </div>
      {t.isTrace&&!!r&&<button className="bench-overlay" aria-pressed={t.compare} onClick={()=>t.setCompare(!t.compare)}>
        {t.compare?<Eye/>:<EyeOff/>}{t.kind==="policy"?"参考姿态":"目标叠影"}</button>}
    </>}
    {full&&t.running&&<button className="bench-full-stop" onClick={()=>void t.command("halt")}><Square/>虚拟急停</button>}
    {t.kind==="twin"&&t.review&&<button className="bench-review" onClick={()=>t.back()}><RotateCcw/>退出记录回放</button>}
  </>
}
function PlaneStrip({t}:{t:Trial}){
  const p=t.store.plane;
  return <div className="bench-strip"><div className="bench-strip-head"><strong>存档验证图</strong><span>均方根误差 · mm</span></div>
    <div>{p?.frames.map((f,i)=><button key={i} aria-pressed={i===t.frameId} onClick={()=>t.setFrame(i)}>
      <span>{String(i+1).padStart(2,"0")}</span><i style={{height:Math.round(f.rms/p.peak*86)+"%"}}/><em>{fixed(f.rms,3)}</em></button>)}</div>
    </div>
}
function Plot({t}:{t:Trial}){
  const {rows,axis,duration,clock}=t;
  const [hover,peek]=useState<number|null>(null);
  const drag=useRef(false);
  const err=t.diff&&t.isTrace;
  const plot=useMemo(()=>{
    if(!rows.length)return null;
    const a=axis+1,b=axis+7;
    let lo=Infinity,hi=-Infinity;
    const first=rows[0][a];
    const only=t.kind==="report";
    const coords=rows.map(r=>{
      const left=err?r[b]-r[a]:only?r[a]-first:r[a],right=err?left:only?left:r[b];
      lo=Math.min(lo,left,right);hi=Math.max(hi,left,right);
      return [r[0],left,right];
    });
    if(err||only){const max=Math.max(Math.abs(lo),Math.abs(hi),only?3.3:.01);hi=max;lo=-max}
    const mid=(lo+hi)/2,half=Math.max((hi-lo)/2,.01)*1.12;
    const y=(v:number)=>50-(v-mid)/half*50;
    const path=(k:number)=>coords.map(v=>fixed(1000*v[0]/(duration||1),3)+","+fixed(y(v[k]),3)).join(" ");
    return {y,a:path(1),b:only||err?"":path(2),coords,lo:mid-half,hi:mid+half};
  },[rows,axis,err,duration,t.kind]);
  const value=(e:React.PointerEvent<HTMLDivElement>)=>{
    const rect=e.currentTarget.getBoundingClientRect();
    return crop((e.clientX-rect.left)/rect.width,0,1)*duration
  };
  if(!plot||!duration)return <div className="bench-empty"><ChartLine/><span>{t.pending?"正在准备数据":t.kind==="twin"?"模拟执行或点动后，在这里对照目标与反馈。":"选取一条轨迹以查看变化。"}</span></div>;
  const now=hover??clock,idx=indexAt(rows,now),sample=plot.coords[idx];
  const stages=t.kind==="grasp"?t.grasp?.times.slice(1,-1):
    t.kind==="recovery"?[3,4,5].map(k=>rows.find(r=>r[15]===k)?.[0]||0):[];
  const posX=pos(now,duration);
  return <div className="bench-plot-wrap">
    <div className="bench-y"><span>{fixed(plot.hi,plot.hi-plot.lo<2?2:1)}°</span><span>{fixed(plot.lo,plot.hi-plot.lo<2?2:1)}°</span></div>
    <div className="bench-plot" role="slider" tabIndex={0} aria-label="试验时间" aria-valuemin={0} aria-valuemax={duration} aria-valuenow={clock}
      onKeyDown={e=>{if(e.key==="ArrowLeft"||e.key==="ArrowRight"){e.preventDefault();e.stopPropagation();t.seek(rows[crop(t.index+(e.key==="ArrowLeft"?-1:1),0,rows.length-1)][0])}}}
      onPointerDown={e=>{if(e.button!==0||t.running)return;e.currentTarget.setPointerCapture(e.pointerId);drag.current=true;t.seek(value(e));peek(null)}}
      onPointerMove={e=>{if(t.running)return;if(drag.current)t.seek(value(e));else peek(value(e))}}
      onLostPointerCapture={()=>{drag.current=false}} onPointerLeave={()=>peek(null)}>
      {[0,1,2,3,4].map(i=><span key={i} className="bench-tick" style={{left:i*25+"%"}}><b>{fixed(i*duration/4,duration<2?2:1)}s</b></span>)}
      {t.kind==="report"&&t.report?.issues.filter(q=>q.axis===axis+1||q.axis===null).flatMap(q=>q.windows).map(([from,to],k)=>
        <i key={k} className="bench-danger-zone" style={{left:pos(from,duration),width:pos(to-from,duration)}}/>)}
      {stages?.map((v,i)=><i key={i} className="bench-divider" style={{left:pos(v,duration)}}/>)}
      <svg viewBox="0 0 1000 100" preserveAspectRatio="none" aria-hidden>
        {[25,50,75].map(y=><line key={y} x2="1000" y1={y} y2={y} stroke="var(--stroke)" strokeOpacity={y===50?.9:.5}/>)}
        {t.kind==="report"&&[-3,3].map(v=><line key={v} x2="1000" y1={plot.y(v)} y2={plot.y(v)} stroke="var(--fault)" strokeOpacity=".65" strokeDasharray="5 5"/>)}
        <polyline points={plot.a} fill="none" stroke={err?"var(--amber)":"var(--signal)"} strokeWidth={plot.b?1.65:2} strokeDasharray={plot.b?"6 3":undefined}/>
        {plot.b&&<polyline points={plot.b} fill="none" stroke="var(--good)" strokeWidth="2"/>}
      </svg>
      <div className="bench-cursor" style={{left:pos(clock,duration)}}/>
      <div className="bench-dot" style={{left:posX,top:plot.y(sample[2])+"%",background:plot.b?"var(--good)":err?"var(--amber)":"var(--laser)"}}/>
      {hover!==null&&!t.running&&<div className="bench-hover" style={{left:posX}}><b style={now>duration*.7?{right:5}:{left:5}}>
        {fixed(now,3)} s　{names[axis]}　{fixed(sample[1],3)}°{plot.b&&" / "+fixed(sample[2],3)+"°"}</b></div>}
    </div>
  </div>
}
export function TrialChart({t}:{t:Trial}){
  const r=t.row;
  if(t.kind==="plane")return <PlaneStrip t={t}/>;
  const go=(d:number)=>t.seek(t.rows[crop(t.index+d,0,t.rows.length-1)]?.[0]||0);
  const compare=t.kind==="policy"?"预测":"反馈";
  return <div className="bench-chart">
    <div className="bench-transport">
      <button className="bench-play" title={t.running?"停止台架":t.playing?"暂停回放":"播放回放"} aria-label={t.running?"停止台架":t.playing?"暂停回放":"播放回放"}
        disabled={!t.duration&&!t.running} onClick={()=>t.running?void t.command("stop"):t.toggle()}>
        {t.running?<Square/>:t.playing?<Pause/>:<Play/>}
      </button>
      <button disabled={t.running||!r} aria-label="上一采样" title="上一采样" onClick={()=>go(-1)}><ChevronLeft/></button>
      <button disabled={t.running||!r} aria-label="下一采样" title="下一采样" onClick={()=>go(1)}><ChevronRight/></button>
      <time title={t.running?"已用时间 / 计划时长，到位复核可能超出计划时间":"当前时刻 / 记录时长"}><b>{fixed(t.clock,2)}</b> / {fixed(t.running?t.state?.planned||t.duration:t.duration,2)} s</time>
      <label className="bench-rate"><select value={t.speed} disabled={t.running} aria-label="试验回放速度" onChange={e=>t.setSpeed(+e.target.value)}>
        {[.25,.5,1,1.5,2].map(v=><option key={v} value={v}>{v}×</option>)}</select><ChevronDown/></label>
      <div className="bench-segment axis-choice">{names.map((k,i)=><button key={k} aria-pressed={t.axis===i} onClick={()=>t.setAxis(i)}>{k}</button>)}</div>
      <div className="bench-files">
        {t.isTrace&&<button className="bench-diff" aria-pressed={t.diff} onClick={()=>t.setDiff(!t.diff)}><ChartLine/>误差</button>}
        <button title="导出样本 CSV" aria-label="导出样本 CSV" disabled={!r||t.running} onClick={()=>t.save(true)}><Download/>CSV</button>
        {t.kind==="twin"&&<button title="导出台架记录 JSON" aria-label="导出台架记录 JSON" disabled={!r||t.running} onClick={()=>t.save()}><FileDown/></button>}
      </div>
    </div>
    <div className="bench-curve">
      <div className="bench-stat">
        <strong>{names[t.axis]} <span>{t.isTrace?t.diff?"跟随误差":"角度对照":"相对起点"}</span></strong>
        {r&&(t.kind==="report"?<>
          <span><i/>位移<b>{fixed(r[t.axis+1]-t.rows[0][t.axis+1])}°</b></span><span><i className="bound"/>限制<b>±3.00°</b></span></>:
          t.diff?<span><i className="diff"/>偏差<b>{fixed(r[t.axis+7]-r[t.axis+1],3)}°</b></span>:<>
            <span><i/>{t.kind==="policy"?"参考":"目标"}<b>{fixed(r[t.axis+1])}°</b></span>
            <span><i className="actual"/>{compare}<b>{fixed(r[t.axis+7])}°</b></span></>)}
      </div>
      <Plot t={t}/>
    </div>
  </div>
}
