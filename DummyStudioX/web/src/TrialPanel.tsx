import React,{useState} from "react";
import {Activity,ArrowRight,ChevronDown,Check,CircleCheck,Clock3,Download,FlaskConical,Gauge,LockKeyhole,
  Minus,Plus,Power,Play,Pause,Square,OctagonAlert,RotateCcw,ShieldCheck,ShieldAlert,ScanLine,MousePointerClick,
  LoaderCircle,SlidersHorizontal,AlertTriangle,X,MoveRight,ChevronRight,ChartNoAxesCombined,Box,FileCheck2,StepBack,StepForward} from "lucide-react";
import {Trial,modes,phases,sourceNames,labNames,faults,Shape,Variant,Issue} from "./trial";
import {crop} from "./model";

function fixed(v:number|undefined|null,n=2){return v!=null&&Number.isFinite(v)?v.toFixed(n):"—"}
const axes=(values:number[])=>values.map(i=>"J"+i).join("、");
const numbers=[0,1,2,3,4,5];
const labels=["基座","大臂","小臂","前臂","腕部","末端"];
const joints=(q:number[])=>q.map((v,i)=><span key={i}>J{i+1}<b>{fixed(v,1)}°</b></span>);
const flags={success:"执行通过",cancelled:"已取消",locked:"急停锁定",fault:"故障中止"};
const recoverySteps=["待命","准备","J2 / J3 收紧","六轴接续","到位复核","保持"];
const caseTitles=["标准夹取 · 35 g","保持张开 · 对照","低摩擦 · 对照","近点夹取 · 60 g","远点夹取 · 80 g"];
function Select<T extends string>({label,value,options,change,disabled=false}:{label:string;value:T;options:Record<T,string>;change:(v:T)=>void;disabled?:boolean}){
  return <label className="bench-select"><select aria-label={label} value={value} onChange={e=>change(e.target.value as T)} disabled={disabled}>
    {(Object.keys(options) as T[]).map(k=><option key={k} value={k}>{options[k]}</option>)}
  </select><ChevronDown/></label>
}
function Group({children,title,extra}:{children:React.ReactNode;title:string;extra?:React.ReactNode}){
  return <div className="bench-group"><div className="bench-line"><strong>{title}</strong>{extra}</div>{children}</div>
}
function Figures({cells}:{cells:[string,string|number,string?][]}){
  return <div className="bench-figures">{cells.map(([name,n,unit])=><div key={name}><small>{name}</small><b>{n}<em>{unit}</em></b></div>)}</div>
}
function issueInfo(a:Issue){
  return a.detail||a.limit==null?a.detail||a.label:fixed(a.first_value)+" / "+Number(a.limit.toFixed(3))+a.unit;
}

function Audit({t}:{t:Trial}){
  const r=t.report,l=t.lastRecord;
  const [more,show]=useState(false);
  return <>
    <div className="bench-line bench-picker"><span>轨迹来源</span><Select label="轨迹来源" value={t.source} options={sourceNames} disabled={t.pending} change={k=>void t.inspect(k)}/>
      <button className="bench-icon" title="重新检查" aria-label="重新检查" disabled={t.pending} onClick={()=>void t.inspect(t.source)}><RotateCcw/></button></div>
    {r&&<>
      <div className={"bench-verdict "+(r.ok?"pass":"block")}>
        {r.ok?<ShieldCheck/>:<ShieldAlert/>}
        <div><strong>{r.ok?"通过虚拟执行预检":r.issues.length+" 项未通过"}</strong>
          <p>{r.first?<>{fixed(r.first.first,3)} s · {r.first.axis?"J"+r.first.axis+" ":""}{r.first.label}</>:
              r.before?"已降速，空间路径保持不变":"已核对采样、限位及场景碰撞"}</p></div>
        {r.first&&<button className="bench-soft" onClick={()=>t.focus(0)}><ScanLine/>首处</button>}
      </div>
      <Figures cells={[["总时长",fixed(r.duration),"s"],["轨迹点",r.count,"点"],["碰撞检查",r.checked,"次"]]}/>
      <Group title="六轴峰值" extra={<span>点击读数定位</span>}>
        <div className="bench-matrix">
          <div><span>轴</span><span>位移 °</span><span>速度 °/s</span><span>加速度 °/s²</span></div>
          {r.axes.map((a,i)=><div key={i} className={i===t.axis?"focus":""}>
            <button onClick={()=>t.setAxis(i)}>J{i+1}</button>
            {(["travel","velocity","acceleration"] as const).map(k=>{
              const code=k==="travel"?"excursion":k,value=a[k];
              const j=r.issues.findIndex(v=>v.code===code&&v.axis===i+1);
              return <button key={k} title={"J"+(i+1)+" · "+fixed(a[k+"_time" as keyof typeof a],3)+" s"} className={j>=0?"bad":""}
                onClick={()=>{t.setAxis(i);if(j>=0)t.focus(j,true);else t.seek(a[k+"_time" as keyof typeof a])}}>{fixed(value)}</button>
            })}
          </div>)}
          <div className="line-limit"><span>上限</span><span>{r.limits.excursion}°</span><span>{r.limits.velocity}°/s</span><span>{r.limits.acceleration}°/s²</span></div>
        </div>
      </Group>
      {!!r.issues.length&&<Group title="拦截位置" extra={<span>首次 / 峰值</span>}>
        <div className="bench-list">{r.issues.slice(0,more?undefined:3).map((a,i)=>
          <div key={i} className={t.issue===i?"selected":""}>
            <button onClick={()=>t.focus(i)} title={"定位首次 · "+a.label}>
              <b>{a.axis?"J"+a.axis:"全局"}</b><span>{a.label}<small>{issueInfo(a)}</small></span><em>{fixed(a.first)} s</em>
            </button>
            <button onClick={()=>t.focus(i,true)} title={"定位峰值 · "+fixed(a.peak)+a.unit}>{fixed(a.peak_time)} s</button>
          </div>)}</div>
        {r.issues.length>3&&<button className="bench-more" onClick={()=>show(!more)}>{more?"收起":"查看全部 "+r.issues.length+" 项"}<ChevronDown/></button>}
      </Group>}
      {r.before&&<p className="bench-tip">时长由 {fixed(r.before.seconds)} s 延至 {fixed(r.duration)} s，最大轴速由 {fixed(r.before.speed)} 降至 {fixed(r.speed)}°/s。只改变本次预检副本。</p>}
      {!r.ok&&!r.retime&&<p className="bench-tip">当前路径不能只靠降速通过。可在示教页调整点位，或选择内置小行程样例。</p>}
      <details className="bench-fold"><summary>REF 约束与检查依据<ChevronRight/></summary>
        <p>相对起点限 3°，速度 5°/s，加速度 20°/s²。最多 {r.limits.max_points} 点和 {r.limits.duration} 秒。固定夹爪开口。</p>
        <p>起点偏差 ≤ {r.limits.start}°，流式软限位余量 2°。关节间隔按最多 1° 细分检查。碰撞包络为保守近似。</p>
        {r.driver_reason&&<p>原驱动返回「{r.driver_reason}」</p>}
        <p>本次检查编号 {r.id}</p>
      </details>
    </>}
    {l&&<button className="bench-to-gate" disabled={!t.gate} onClick={()=>t.openReview(true)}><LockKeyhole/>历史姿态复核 · {t.gate?.refused} 条被拒绝<ChevronRight/></button>}
  </>
}
function AuditActions({t}:{t:Trial}){
  const r=t.report;
  return <>
    {r?.ok?<button className="bench-primary" onClick={()=>t.switchTo("control")} disabled={t.pending}>进入虚拟控制<ArrowRight/></button>:
      r?.retime?<button className="bench-primary" disabled={t.pending} onClick={()=>void t.inspect(t.source,true)}><Clock3/>仅降速至 {fixed(r.candidate_seconds)} s 并复检</button>:
        <button className="bench-primary" disabled={t.pending||!t.state} onClick={()=>void t.inspect("cycle")}><Activity/>试用六轴往返样例</button>}
    <button className="bench-quiet" aria-label="导出预检报告" title="导出 JSON 报告" disabled={!r||t.pending} onClick={()=>t.save()}><Download/></button>
  </>
}
function Control({t}:{t:Trial}){
  const s=t.state;
  if(!s)return null;
  const ready=s.phase==="ready",sleep=s.phase==="sleep",idle=s.phase==="idle",disabled=!ready||t.pending;
  const rec=s.receipt;
  const run=(op:string,p={})=>void t.command(op,p);
  const loadOK=t.report?.ok&&(sleep||idle)&&!t.pending;
  const loaded=t.report?.ok&&t.report.rows[0].slice(1,7).every((q,i)=>Math.abs(q-s.origin[i])<.0001)&&Math.abs(t.report.rows[0][7]-s.gap)<.0001;
  return <>
    <div className="bench-device"><div><Activity/><strong>REF 虚拟台架</strong></div><em data-state={s.phase}><i/>{phases[s.phase]}</em></div>
    <div className="bench-power">
      <button className={!loaded&&loadOK?"recommend":""} disabled={!loadOK} onClick={()=>run("load")}>装载虚拟起点</button>
      <button disabled={!(idle||sleep)||t.pending} className={sleep&&loaded?"recommend":""} onClick={()=>run(sleep?"wake":"sleep")}><Power/>{sleep?"唤醒":"休眠"}</button>
      <button disabled={!(ready||idle||t.running)||(t.pending&&!t.running)} className={idle&&loaded?"recommend":""} onClick={()=>run(ready||t.running?"disable":"enable")}>{ready||t.running?"失能":"使能"}</button>
    </div>
    <div className="bench-statusline">
      <span>{t.report?.name||"未选轨迹"}</span>
      <button disabled={t.running||t.pending} onClick={()=>t.switchTo("audit")}>更换<ChevronRight/></button>
    </div>
    {s.problem?<p className="bench-tip bad">{s.problem}</p>:t.running?<p className="bench-tip">20 ms 指令周期 · 5 ms 控制周期 · 已记录 {s.total} 帧</p>:
      <p className="bench-tip">{!t.report?.ok?"轨迹未通过预检。可在下方独立点动模型。":!loaded?(ready?"请先失能，再装载虚拟起点。":"请装载本次轨迹的虚拟起点。"):
          sleep?"起点已就绪，下一步唤醒虚拟台架。":idle?"已唤醒，下一步使能虚拟模型。":s.blockers[0]||"起点与限位通过，可模拟执行。"}</p>}
    <div className="bench-line"><span>故障注入</span><Select label="故障注入" value={t.fault} options={faults} change={t.setFault} disabled={t.running||t.pending}/></div>
    {rec&&<div className={"bench-receipt "+(rec.status==="success"?"pass":rec.status==="cancelled"?"":"block")}>
      <div className="bench-line"><strong>{flags[rec.status]} · {rec.commands} 帧</strong><span>峰差 {fixed(rec.peak,3)}°</span></div>
      <p>{rec.confirmed?"已确认退出流式":"未获停止确认"} · {rec.reason}</p></div>}
    <Group title="关节点动" extra={<div className="bench-segment">{[.1,.5,1].map(x=><button key={x} aria-pressed={t.step===x} onClick={()=>t.setStep(x)}>{x}°</button>)}</div>}>
      <div className="bench-jogs">
        {s.q.map((q,i)=><div key={i} className={t.axis===i?"focus":""}>
          <button onClick={()=>t.setAxis(i)}><b>J{i+1}</b><span>{labels[i]}</span></button>
          <span>{fixed(q,3)}°</span>
          {[-1,1].map(d=><button key={d} title={"J"+(i+1)+(d>0?" 正向":" 负向")+"点动"} aria-label={"J"+(i+1)+(d>0?" 正向":" 负向")+"点动"} disabled={disabled}
            onClick={()=>run("jog",{axis:i+1,step:d*t.step})}>{d>0?<Plus/>:<Minus/>}</button>)}
        </div>)}
      </div>
      <div className="bench-power">
        <button disabled={disabled} onClick={()=>run("origin")}>返回台架起点</button>
        <button disabled={disabled} onClick={()=>run("home")}>原点</button>
        <button disabled={disabled} onClick={()=>run("rest")}>收纳位</button>
      </div>
      <div className="bench-gap"><span>开口 {fixed(s.gap,0)} mm</span>{[0,25,55].map(g=><button key={g} disabled={disabled} aria-pressed={s.gap===g} onClick={()=>run("grip",{gap:g})}>{g===0?"闭合":g===55?"张开":"标准"}</button>)}</div>
      <p className="bench-tip">相对装载起点累计不超过 3°。开口仅改变虚拟几何。点动时不注入故障。</p>
    </Group>
    <Group title="台架事件" extra={<span>本次会话</span>}>
      <div className="bench-log">{[...s.events].reverse().slice(0,9).map((v,i)=><div key={i}><time>{v.at}</time>{v.message}</div>)}</div>
    </Group>
  </>
}
function ControlActions({t}:{t:Trial}){
  const s=t.state;
  if(!s)return null;
  const locked=s.phase==="fault"||s.phase==="locked";
  return <>
    {locked?<button className="bench-primary" disabled={t.pending} onClick={()=>void t.command("reset")}><RotateCcw/>复位</button>:
      <button className="bench-primary" disabled={t.pending||s.phase!=="ready"||!!s.blockers.length||s.report_id!==t.report?.id||t.review} onClick={()=>void t.command("run")}><Play/>模拟执行</button>}
    <button className="bench-stop" disabled={!t.running} onClick={()=>void t.command("stop")}><Square/>停止</button>
    <button className="bench-halt" disabled={s.phase==="locked"} onClick={()=>void t.command("halt")}><OctagonAlert/>虚拟急停</button>
  </>
}

function GraspPanel({t}:{t:Trial}){
  const g=t.grasp;
  if(!g)return null;
  const r=t.row,m=g.metrics;
  const options=Object.fromEntries(caseTitles.map((s,i)=>[String(i),s]));
  if(t.custom)options["-1"]="自定义接触实验";
  return <>
    <div className="bench-line bench-picker"><span>实验组</span><Select label="实验组" options={options} value={String(t.caseId)} change={v=>t.pickCase(+v)} disabled={t.pending}/></div>
    <div className={"bench-verdict "+(m.placed?"pass":"block")}>{m.placed?<CircleCheck/>:<AlertTriangle/>}<div>
      <strong>{m.placed?"完成抓取与放置":g.mode==="open"?"未夹取 · 方块留在原位":m.lift>0.1?"未送达 · 方块滑落":"未抓起"}</strong>
      <p>MuJoCo {g.version} · {g.steps.toLocaleString()} 步 · {g.dt*1000} ms</p></div></div>
    <Figures cells={[["最大提升",fixed(m.lift,1),"mm"],["落点偏差",fixed(m.error),"mm"],["双侧接触",fixed(m.bilateral_ms/1000),"s"]]}/>
    {g.lift_goal&&g.lift_goal<80?<p className="bench-tip">靠近工作区边缘，本次提升目标调整为 {g.lift_goal} mm，给 J3 留出关节余量。</p>:null}
    <Group title="接触反馈" extra={<span>{g.grams} g · 摩擦系数 {g.friction}</span>}>
      {r&&<div className="bench-force">
        {["左指","右指"].map((v,i)=><div key={v}><span>{v}</span><i><b style={{width:crop(r[22+i]/Math.max(m.peak_N,1)*100,0,100)+"%"}}/></i><em>{fixed(r[22+i])} N</em></div>)}
        <div><span>开口</span><i><b style={{width:crop(r[14]/60*100,0,100)+"%"}}/></i><em>{fixed(r[14],1)} mm</em></div>
      </div>}
      <div className="bench-steps">{g.stages.map((s,i)=><button key={s} aria-pressed={r?.[24]===i} onClick={()=>t.seek(g.times[i])}>{s}</button>)}</div>
      {!!m.unexpected?.length&&<p className="bench-tip bad">额外碰撞 · {m.unexpected.join("，")}</p>}
    </Group>
    <Group title="合成顶视定位" extra={<span>OpenCV · 640 × 480</span>}>
      <div className="bench-vision">
        <svg viewBox="0 0 640 480" aria-label="合成视图检测结果">
          <pattern id="bench-square" width="40" height="40" patternUnits="userSpaceOnUse"><path d="M40 0H0V40" fill="none" stroke="#39505e" strokeWidth="2"/></pattern>
          <rect width="640" height="480" fill="#172e3e"/><rect width="640" height="480" fill="url(#bench-square)"/>
          <circle cx="126" cy="146" r="19" fill="#f29837"/><rect x="385" y="105" width="41" height="36" fill="#269b49"/>
          <path d={"M0 "+g.vision.pixel[1]+"H640M"+g.vision.pixel[0]+" 0V480"} stroke="#66c7ff" strokeWidth="3" strokeDasharray="8 6"/>
          <rect x={g.vision.bbox[0]} y={g.vision.bbox[1]} width={g.vision.bbox[2]} height={g.vision.bbox[3]} fill="#2fabe8" stroke="#bcf6ff" strokeWidth="4"/>
          <circle cx={g.vision.pixel[0]} cy={g.vision.pixel[1]} r="5" fill="white"/>
        </svg>
        <div><span>中心 {g.vision.pixel.map(v=>fixed(v,1)).join(" / ")} px</span><span>估计 {g.vision.xy.map(v=>fixed(v,1)).join(" / ")} mm</span><span>偏差 {fixed(g.vision.error,3)} mm</span></div>
      </div>
    </Group>
    {t.store.grasp?.can_compute?<Group title="自定义接触实验" extra={<span>本机重算</span>}>
      <div className="bench-sliders">{([["x","X",158,230],["y","Y",-92,-20],["grams","质量",20,120]] as const).map(([k,name,min,max])=>
        <label key={k}><span>{name}</span><input type="range" min={min} max={max} value={t.shape[k]} aria-label={"方块"+name} disabled={t.pending} onChange={e=>t.edit({...t.shape,[k]:+e.target.value})}/><b>{t.shape[k]} {k==="grams"?"g":"mm"}</b></label>)}</div>
      <div className="bench-line"><Select label="接触方式" options={{grip:"正常夹取",open:"保持张开",slip:"低摩擦"}} value={t.shape.mode}
          disabled={t.pending} change={v=>t.edit({...t.shape,mode:v as Shape["mode"]})}/>
        <button className="bench-soft" disabled={t.pending} onClick={()=>void t.compute()}>{t.pending?<LoaderCircle className="spin"/>:<FlaskConical/>}重新仿真</button></div>
      </Group>:<p className="bench-tip">内置五组物理记录。可在有物理依赖的 Windows 桌面入口重算。</p>}
    <p className="bench-tip">36 mm 自由方块，双指按平移近似。固定目标在基座平面 [195, 70] mm。使用假定摩擦、重力补偿与合成相机，力值只用于比较实验组。</p>
  </>
}

function PolicyPanel({t}:{t:Trial}){
  const p=t.policy,e=t.episode;
  if(!p||!e)return null;
  const m=t.grade(p),s=t.grade(e);
  return <>
    <div className="bench-line bench-picker"><span>验证片段</span><Select label="验证片段" value={String(t.episodeId)} change={v=>t.pickEpisode(+v)}
      options={Object.fromEntries(p.episodes.map((ep,i)=>[i,ep.name+" · "+ep.n+" 帧"]))}/></div>
    {p.recent_metrics&&<div className="bench-line"><span>预测方式</span><Select label="预测方式" value={t.variant} change={v=>t.pickVariant(v as Variant)}
      options={{default:"原时间集成",recent:"近期加权",direct:"只取最新预测"}}/></div>}
    <div className={"bench-verdict "+(m.mean_deg<m.hold_deg?"pass":"block")}><ChartNoAxesCombined/><div>
      <strong>{m.mean_deg<m.hold_deg?"平均误差低于保持基线":"平均误差高于保持基线"}</strong>
      <p>{p.episodes.length} 段 · {p.n.toLocaleString()} 帧 · 提前 {p.lead} 帧的开环对比</p></div></div>
    <Figures cells={[["六轴平均",fixed(m.mean_deg),"°"],["保持基线",fixed(m.hold_deg),"°"],["最大偏差",fixed(m.peak_deg),"°"]]}/>
    <Group title="当前片段" extra={<span>平均 {fixed(s.mean_deg)}° · 基线 {fixed(s.hold_deg)}°</span>}>
      <div className="bench-mae">{s.mae.slice(0,6).map((v,i)=><button key={i} aria-pressed={t.axis===i} onClick={()=>t.setAxis(i)}>
        <span>J{i+1}</span><i><b style={{width:100*v/Math.max(.01,...s.mae.slice(0,6))+"%"}}/></i><b>{fixed(v)}°</b><em>{fixed(s.p95[i])}°</em></button>)}
        <small>绝对误差　平均 / 第 95 百分位</small></div>
    </Group>
    {t.row&&<p className="bench-tip">夹爪标量 · 参考 {fixed(t.row[15],3)}，预测 {fixed(t.row[16],3)}。未换算为毫米，视图开口固定 25 mm。</p>}
    <p className="bench-tip">双相机 ACT · 第 {p.epoch} 轮权重。参考为未来实测关节角，基线为保持当前姿态。此处读取离线评估结果，无在线推理或下发入口。</p>
    {e.n!==e.info_steps&&<p className="bench-tip">目录标注 {e.info_steps} 帧，按已对齐数组使用 {e.n} 帧。</p>}
  </>
}
function LabPanel({t}:{t:Trial}){
  const plane=t.store.plane;
  return <>
    <div className="bench-labs">{(Object.keys(labNames) as (keyof typeof labNames)[]).map(k=>
      <button key={k} disabled={t.pending} aria-pressed={k===t.lab} onClick={()=>void t.openLab(k)}>{labNames[k]}</button>)}</div>
    {t.lab==="grasp"?<GraspPanel t={t}/>:t.lab==="policy"?<PolicyPanel t={t}/>:t.lab==="plane"&&plane?<>
      <div className="bench-verdict pass"><ScanLine/><div><strong>顶视平面 · 存档复核</strong><p>AprilTag 36h11 · {plane.frames.length} 张验证图 · {plane.n} 个中心</p></div></div>
      <Figures cells={[["均方根",fixed(plane.rms,3),"mm"],["P95",fixed(plane.p95,3),"mm"],["最大值",fixed(plane.peak,3),"mm"]]}/>
      <Group title="逐图误差" extra={<span>均方根 / 最大值</span>}>
        <div className="bench-mae">{plane.frames.map((f,i)=><button key={i} aria-pressed={t.frameId===i} onClick={()=>t.setFrame(i)}>
          <span>{String(i+1).padStart(2,"0")}</span><i><b style={{width:f.rms/plane.peak*100+"%"}}/></i><b>{fixed(f.rms,3)}</b><em>{fixed(f.peak,3)}</em></button>)}</div>
      </Group>
      <p className="bench-tip">使用 {plane.version.slice(0,8)} 的顶视单应矩阵和独立验证帧，复算标记中心到标定板坐标的误差。仅衡量该平面，不代表夹爪或基座定位精度。</p>
      <p className="bench-tip">当前显示检测结果示意图。没有接入相机，也未复制原图。</p>
    </>:t.lab==="recovery"&&t.row?<>
      <div className="bench-verdict"><Activity/><div><strong>分段回收 · 虚拟反馈</strong><p>原 REF 独立台架记录 · {t.rows.length} 帧</p></div></div>
      <Figures cells={[["时长",fixed(t.duration,3),"s"],["周期","5","ms"],["确认",t.row[16]?"已到位":"等待"]]}/>
      <Group title="阶段定位">{recoverySteps.slice(2).map((name,i)=>{
        const tt=t.rows.find(r=>r[15]===i+2)?.[0];
        return <button className="bench-recovery" key={name} aria-pressed={t.row[15]===i+2} disabled={tt===undefined} onClick={()=>t.seek(tt||0)}><b>0{i+1}</b>{name}<em>{fixed(tt,3)} s</em><ChevronRight/></button>
      })}</Group>
      <Group title="模型反馈"><div className="bench-readings">{joints(t.row.slice(7,13))}</div></Group>
      <button className="bench-to-gate" disabled={!t.gate} onClick={()=>t.openReview(true)}><ShieldAlert/>检查起点限制和六类故障<ChevronRight/></button>
      <p className="bench-tip">此记录包含边界外的虚拟初值，仅在原独立回收模型中复现。不能把它载入流式调试或用于真机回零。</p>
    </>:null}
  </>
}

export function TrialPanel({t}:{t:Trial}){
  return <div className="bench-panel">
    <div className="bench-tabs" role="group" aria-label="试验台功能">{(Object.keys(modes) as (keyof typeof modes)[]).map((k,i)=>{
      const Icon=[FileCheck2,SlidersHorizontal,FlaskConical][i];
      return <button key={k} aria-pressed={t.mode===k} disabled={t.running||t.pending} onClick={()=>t.switchTo(k)}><Icon/>{modes[k]}</button>
    })}</div>
    <div className="bench-scroll" key={t.mode+(t.mode==="lab"?t.lab:"")}>
      {t.pending&&<div className="bench-loading"><LoaderCircle className="spin"/>{t.mode==="lab"?"正在加载本机实验":t.mode==="audit"?"正在核对轨迹":"正在更新台架"}</div>}
      {t.error&&<div className="bench-error" role="alert"><AlertTriangle/><div>{t.error}
        {(!t.state||t.error.includes("会话"))&&<button className="bench-soft" onClick={()=>t.restart()}>重开台架</button>}</div>
        <button aria-label="关闭提示" onClick={()=>t.fail("")}><X/></button></div>}
      {t.mode==="audit"?<Audit t={t}/>:t.mode==="control"?<Control t={t}/>:<LabPanel t={t}/>}
    </div>
    <div className="bench-foot">
      {t.mode==="audit"?<AuditActions t={t}/>:t.mode==="control"?<ControlActions t={t}/>:<>
        <button className="bench-primary" disabled={t.pending||(!t.rows.length&&t.kind!=="plane")} onClick={()=>t.save()}><Download/>导出实验记录</button>
        <button className="bench-quiet" onClick={()=>t.switchTo("audit")} disabled={t.pending}>返回预检</button></>}
    </div>
  </div>
}
