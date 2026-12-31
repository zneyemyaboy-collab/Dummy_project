import React,{useState} from 'react';
import { Activity,ArrowRight,Cable,Camera,Cctv,ChevronRight,CircleHelp,Clock3,Eye,FastForward,History,Layers,LoaderCircle,Maximize2,Minimize2,Pause,Play,Power,ScanEye,TriangleAlert,Unplug,Video,VideoOff,X } from 'lucide-react';
import {ToolButton} from './controls';
import {Model,Tool,Waypoint,round,timeLabel,uiNames} from './model';
import {Observer,Side,phaseLabel} from './observe';

const idList=(axes:number[])=>axes.map(v=>"J"+v).join("、");
const shortTime=(s:string|null)=>s?.split("T")[1]?.slice(0,8)??"—";
const fmt=(v:number|null|undefined,digits=1)=>v==null?"—":v.toFixed(digits);
const temp=(v:number|null|undefined)=>v==null?"未知":fmt(v)+" ℃";
function Notice({children,danger=false}:{children:React.ReactNode;danger?:boolean}){
  return <div className={"obs-notice"+(danger?" warn":"")}>{danger?<TriangleAlert/>:<CircleHelp/>}<span>{children}</span></div>
}

export function ObservePanel({o,model,available,point,tool,setTool,fromSample,onView}:{o:Observer;model:Model;available:boolean;point:Waypoint;tool:Tool;setTool:(v:Tool)=>void;fromSample:()=>void;onView:()=>void}){
  const {data:d,pending,active,historical}=o, s=d.sample;
  const [compare,C]=useState<"rest"|"target">("rest");
  const allActive=active||pending;
  const isStarting=["checking","identity","starting","closing"].includes(d.phase);
  const dual=active&&d.mode==="dual";
  const canPlan=!!s&&s.source==="ref_live"&&!s.limit_axes.length&&!s.enabled&&s.fault===0&&s.state===0;
  const ref=compare==="rest"?model.presets.resting:point.q;
  const targetString=compare==="rest"?"收纳角":"仿真目标";
  return <>
    <div className="top-inspector obs-top">
      <div className="row title-row"><h2>实机观测</h2><span className={"live-tag "+d.phase}>{isStarting?<LoaderCircle className="spin"/>:<i/>}{phaseLabel[d.phase]}</span></div>
      {!historical&&<div className="ob-actions">
        {allActive?<button className="secondary unplug" disabled={pending||d.phase==="closing"} onClick={()=>void o.disconnect()}><Unplug/>断开</button>:
          <button className="secondary" disabled={!available} onClick={()=>void o.connect("ref")}><Cable/>连接六轴</button>}
        {dual?<button className="secondary" disabled={pending||isStarting} onClick={()=>void o.connect("ref")}><VideoOff/>仅看六轴</button>:
          <button className="primary" disabled={!available||pending||isStarting} onClick={()=>void o.connect("dual")}><Video/>双相机</button>}
      </div>}
    </div>
    <div className="inscroll observation">
      {d.message&&<Notice danger={d.phase==="error"||d.phase==="stale"}>{d.message}</Notice>}
      {!available&&!historical&&<Notice>USB 只读采集在 Windows 端运行。此处可以查看历史记录。</Notice>}
      {o.stopNote&&!active&&!historical&&<div className="obs-ended">{o.stopNote}</div>}
      {!s&&!allActive&&<>
        <section className="onboard">
          <h3>只读连接</h3>
          <div className="explainer"><Activity/><div><b>六轴与主控</b><p>从 REF 读取关节角、故障和芯片温度。休眠时也能看快照。</p></div></div>
          <div className="explainer"><Camera/><div><b>俯视与腕部</b><p>两路 USB 画面按发送时间配对。打开前需先让三机处于工作状态。</p></div></div>
          <div className="explainer"><Layers/><div><b>姿态对照</b><p>实色显示测量值，蓝色叠影显示仿真目标。拖动目标不会驱动电机。</p></div></div>
        </section>
        <section className="history-card">
          <button onClick={()=>{onView();o.enterHistory()}} disabled={!o.config}><History/><span>查看六轴实测记录<small>{o.config?.history.rows.length||"—"} 帧 · 历史回放 · 无需设备</small></span><ChevronRight/></button>
        </section>
        <Notice>不会自动唤醒、使能或改变夹爪。主控或相机被占用时，请先停止其他采集任务。</Notice>
      </>}
      {isStarting&&<div className="obs-wait"><LoaderCircle className="spin"/><p>{phaseLabel[d.phase]}</p><small>{d.phase==="closing"?"等待相机释放与接口关闭":"此时仍可取消或切回调姿"}</small></div>}
      {s&&<>
        <div className="obs-metrics">
          <div><small>{historical?"当时电机":"电机"}</small><b>{s.enabled?"已使能":"已失能"}</b></div>
          <div><small>{historical?"当时故障":"故障"}</small><b>{s.fault?"代码 "+s.fault:"无故障"}</b></div>
          <div><small>{historical?"记录帧":"REF 温度"}</small><b>{historical?s.number:temp(s.temperature_c)}</b></div>
        </div>
        <div className="obs-section">
          <div className="row title-row"><h3>关节对照 <small>°</small></h3>
            <select aria-label="对照基准" onChange={e=>C(e.target.value as "target"|"rest")} value={compare}>
              <option value="rest">收纳参考</option><option value="target">仿真目标</option>
            </select></div>
          <table className="obs-table"><thead><tr><th>轴</th><th>实测</th><th>{targetString}</th><th>偏差</th></tr></thead>
            <tbody>{s.q.map((v,i)=>{
              const diff=v-ref[i],angle=s.limit_axes.includes(i+1),out=s.start_axes.includes(i+1);
              return <tr key={i} className={angle?"limit":out?"start":""}
                         title={"J"+(i+1)+"　"+(s.arrived[i]?"到位标志已置位":"未报告到位")+"　"+(angle?"超出模型行程":out?"超出起始角窗口":"角度在参考窗口内")}>
                <th><i/>J{i+1}</th><td>{fmt(v,4)}</td><td>{fmt(ref[i],2)}</td><td>{diff>0?"+":""}{fmt(diff,3)}</td>
              </tr>
            })}</tbody>
          </table>
          <div className="axis-notes">
            {!!s.limit_axes.length&&<p className="limit"><i/>{idList(s.limit_axes)} 超出模型行程</p>}
            {!!s.start_axes.length&&<p className="start"><i/>{idList(s.start_axes)} 超出起始角窗口</p>}
            {!s.limit_axes.length&&!s.start_axes.length&&<p>角度在参考范围内 · 不代表运动许可</p>}
          </div>
        </div>
        <div className="obs-section">
          <div className="row title-row"><h3>实测正解</h3><button className="text-btn compact" onClick={()=>setTool(tool==="tcp"?"gripper_center":"tcp")}>{uiNames[tool]} ↔</button></div>
          <div className="measure-xyz">{s.pose[tool].xyz.map((v,i)=><span key={i} className={"dim"+i}><b>{"XYZ"[i]}</b>{v.toFixed(2)}</span>)}<small>mm</small></div>
          <div className="measure-xyz">{s.pose[tool].rpy.map((v,i)=><span key={i} className={"dim"+i}><b>R{"XYZ"[i]}</b>{v.toFixed(1)}</span>)}<small>°</small></div>
          <p className="fineprint">夹爪开口无反馈，实色模型按 25 mm 示意。</p>
        </div>
        {!historical&&<div className="obs-section">
          <div className="row title-row"><h3>观测质量</h3><span className="micro">{shortTime(s.at)}</span></div>
          <dl><dt>采样频率</dt><dd>{s.hz>0?fmt(s.hz)+" Hz":"统计中"}</dd>
            <dt>最旧关节反馈</dt><dd>{fmt(s.age_ms,0)} ms</dd>
            <dt>USB 往返</dt><dd>{fmt(s.rtt_ms,2)} ms</dd>
            <dt>有效 / 丢弃</dt><dd>{d.received} / {s.dropped}</dd>
            <dt>到位标志</dt><dd>{s.arrived.filter(Boolean).length} / 6</dd>
            <dt>电机温度</dt><dd>未知</dd>
          </dl>
        </div>}
        {dual&&<div className="obs-section"><h3>相机板 · 启流前读数</h3>
          {(["top","wrist"] as const).map(k=><div className="row title-row board-temp" key={k}>
            <span>{k==="top"?"俯视":"腕部"} · {d.boards[k]?.port??"—"}</span><span>{d.boards[k]?.low?"低功耗":"工作档"}　{temp(d.boards[k]?.temp_c)}</span>
          </div>)}
          <p className="fineprint">温度采于 {shortTime(d.boards.wrist?.at||null)}。图传期间不抢占端口。</p></div>}
        {s.source==="ref_sleep"&&<Notice>主控在休眠。仅显示本次读取的关节快照，无法以该快照规划。双相机需要先断开观察，再运行项目根目录的「手动唤醒三机（不使能）」。</Notice>}
        {historical&&<Notice>这是已有的设备记录，电机与到位状态只代表采样当时。没有连接设备。</Notice>}
      </>}
    </div>
    {(s||historical)&&<div className="action-foot obs-foot">
      <div className="row switches">
        <button aria-pressed={o.overlay} onClick={()=>o.Overlay(!o.overlay)}><span className={"toggle"+(o.overlay?" checked":"")}/> 目标叠影</button>
        <button aria-pressed={o.cast} onClick={()=>o.Cast(!o.cast)}><span className={"toggle"+(o.cast?" checked":"")}/> 腕部视锥</button>
      </div>
      {o.cast&&<p className="fineprint">视锥参考旧 400×240 内参，当前视频为 640×480。</p>}
      {historical?<button className="secondary wide" onClick={()=>{o.Run(false);o.Record(-1)}}><X/>退出记录回放</button>:
        <button className="secondary wide" disabled={!canPlan} onClick={fromSample}>
          <ArrowRight/>{canPlan?"以实测为起点预演":"实测起点不可用于规划"}
        </button>}
    </div>}
  </>
}

function mapped(m:number[][],x:number,y:number){
  const a=m.map(row=>row[0]*x+row[1]*y+row[2]);return [a[0]/a[2],a[1]/a[2]];
}
function CameraTile({o,side}:{o:Observer;side:Side}){
  const [cursor,Cursor]=useState<number[]|null>(null);
  const full=o.zoom===side;
  const frame=o.data.pair?.[side],image=o.data.images?.[side];
  const plane=side==="top"?o.config?.top:null;
  const corners=plane?[[0,0],[plane.board[0],0],plane.board,[0,plane.board[1]]].map(v=>mapped(plane.board_to_pixel,v[0],v[1]).join(",")).join(" "):"";
  function pointer(e:React.PointerEvent<SVGSVGElement>){
    if(!plane)return;
    const r=e.currentTarget.getBoundingClientRect();
    const xy=mapped(plane.pixel_to_board,640*(e.clientX-r.left)/r.width,480*(e.clientY-r.top)/r.height);
    Cursor(xy.every((v,i)=>v>=0&&v<=plane.board[i])?xy:null)
  }
  return <section className={"view-tile "+(full?"zoomed":"")}>
    <div className="picture" onDoubleClick={()=>o.Zoom(full?null:side)}>
      {image&&frame?<img alt={side==="top"?"俯视实时画面":"腕部实时画面"} draggable={false} src={"data:image/jpeg;base64,"+image}/>:<div className="no-picture"><VideoOff/><span>{o.data.phase==="sleep"?"相机休眠":o.data.phase==="dual"?"等待新鲜画面":"等待连接"}</span></div>}
      {!!image&&!!plane&&o.showGrid&&<svg className="plane-ref" viewBox="0 0 640 480" onPointerMove={pointer} onPointerLeave={()=>Cursor(null)}>
        <polygon points={corners} fill="#14ac9230" stroke="#37ffd2" strokeWidth={2} strokeDasharray="7 3"/>
        {Array.from({length:4},(_,i)=>{const a=mapped(plane.board_to_pixel,38*(i+1),0),b=mapped(plane.board_to_pixel,38*(i+1),220);return <line key={i} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} stroke="#a3ffec90" strokeWidth={1}/>})}
      </svg>}
    </div>
    <div className="camera-facts">
      <h3>{side==="top"?"俯视":"腕部"} <small>{o.data.boards[side]?.port||"USB"}</small></h3>
      <div className="camera-kpi"><b>{frame?fmt(frame.fps):"—"}</b> fps</div>
      <small>{frame?"640 × 480　#"+frame.seq:"未收到配对帧"}</small>
      {plane&&<button aria-pressed={o.showGrid} onClick={()=>o.Grid(!o.showGrid)}><ScanEye/>平面参考</button>}
      {o.showGrid&&plane&&<small>{cursor?"X "+fmt(cursor[0])+"  Y "+fmt(cursor[1])+" mm":"历史标定板范围"}</small>}
      {full&&<p>{plane?"仅为标定板平面位置参考，并非三维基座坐标。":"画面采用原始方向。视锥未按当前图像尺寸重新标定。"}</p>}
    </div>
    <ToolButton label={full?"还原画面":"放大"+(side==="top"?"俯视":"腕部")} extra="enlarge" onClick={()=>o.Zoom(full?null:side)}>{full?<Minimize2/>:<Maximize2/>}</ToolButton>
  </section>
}

export function CameraDock({o}:{o:Observer}){
  const pair=o.data.pair;
  return <section className="camera-dock">
    <div className="cam-header"><b><Video/>双 USB 图传</b><button className="align-mode" aria-pressed={o.synchronized} onClick={()=>o.Sync(!o.synchronized)}
      title="等待前后关节样本，使用图对发送时刻的插值姿态"><i className={"toggle"+(o.synchronized?" checked":"")}/>姿态同步</button>
      <span>{pair?"发送时差 "+fmt(pair.skew_ms,2)+" ms":"无有效图对"}</span>
      <span>{pair?"图龄 "+fmt(pair.age_ms,0)+" ms":""}</span><span>{pair?(pair.q?"关节插值可用":"缺少包围样本"):""}</span><small>本机预览 · 不录制</small></div>
    <div className="camera-panes"><CameraTile o={o} side="top"/><CameraTile o={o} side="wrist"/></div>
  </section>
}

export function HistoryBar({o}:{o:Observer}){
  const rows=o.config!.history.rows;
  const row=rows[o.record];
  return <section className="history-bar">
    <div className="row title-row"><div className="row"><History/><b>收纳过程 · 实测记录</b><span className="record-label">离线</span></div>
      <div className="row"><button className="play" onClick={o.historyToggle} title={o.running?"暂停记录":"播放记录"} aria-label={o.running?"暂停记录":"播放记录"}>{o.running?<Pause/>:<Play fill="currentColor"/>}</button></div>
      <div className="timecode">{o.record+1} / {rows.length} 帧　{timeLabel(row[0]/1000)} / {timeLabel(rows[rows.length-1][0]/1000)}</div></div>
    <div className="record-chart">
      <svg viewBox="0 0 1000 55" preserveAspectRatio="none">
        {[1,2,5].map((j,i)=><polyline key={j} fill="none" stroke={["#4278bd","#df5539","#16a585"][i]} strokeWidth="1.8"
          points={rows.map((r,k)=>[k*1000/(rows.length-1),27-6*(r[j+1]-[0,-75,180,0,0,0][j])].join(",")).join(" ")}/>)}
      </svg>
      <input type="range" min={0} max={rows.length-1} step={1} value={o.record} aria-label="记录帧" onChange={e=>{o.Run(false);o.Record(+e.target.value)}}/>
    </div>
    <div className="record-legend"><span>与收纳位的偏差</span><b>J2</b><b>J3</b><b>J6</b></div>
  </section>
}
