import React,{useLayoutEffect,useRef,useState} from "react";
import {GripVertical,Maximize2,Minimize2} from "lucide-react";
import { Plus, ArrowUp,ArrowDown,Trash2, Copy,Download,CodeXml,ChevronDown,Check, LoaderCircle,
    Box,Route,ArrowDownToLine,MousePointer2,Move3D,Rotate3D,Scan,Grid2X2,Layers3,Focus,
    Maximize,Minimize, Terminal, ChevronRight,FileCode, Play, RefreshCw, CornerDownRight, Workflow,
    ListRestart, Dices, Square, Settings2, CircleCheck, AlertTriangle, Shapes, X, Cable, SlidersHorizontal } from "lucide-react";
import {Waypoint,Program,Plan,BoxSpec,Mode,Flags,ViewName,asPython,standalone,download,round,timeLabel,RosInfo} from "./model";
import {Numeric,Slider,Triple,ToolButton} from "./controls";

export function MiniArm({q}:{q:number[]}){
  const a=(q[1]-90)*Math.PI/180,b=(q[1]+q[2]-90)*Math.PI/180,c=b+q[4]*Math.PI/180;
  const x1=12+13*Math.cos(a),y1=30+13*Math.sin(a);
  const x2=x1+14*Math.cos(b)-4*Math.sin(b),y2=y1+14*Math.sin(b)-4*Math.cos(b);
  const x3=x2+10*Math.cos(c),y3=y2+10*Math.sin(c);
  return <svg className="miniarm" viewBox="-9 -4 62 54" fill="none" strokeLinecap="round" strokeLinejoin="round">
    <path stroke="#a3adb8" strokeWidth="1.5" d="M-2 40H47"/>
    <path stroke="#4b5561" strokeWidth="6.8" d="M6 36h10"/>
    <path stroke="#343c48" strokeWidth="4.8" d={'M12 34L12 30L'+x1+' '+y1+'L'+x2+' '+y2+'L'+x3+' '+y3}/>
    <path stroke="#d9dee4" strokeWidth="1.5" d={'M12 30L'+x1+' '+y1+'L'+x2+' '+y2}/>
    {[[12,30],[x1,y1],[x2,y2]].map(([x,y],i)=><circle key={i} cx={x} cy={y} r="2.8" fill="#e94d35" stroke="#414953" strokeWidth="1.2"/>)}
    <path transform={'translate('+x3+','+y3+') rotate('+c*180/Math.PI+')'} d="M0 -3h5M0 3h5M0 -3v6" stroke="#394452" strokeWidth="1.7"/>
  </svg>
}

export function Teach({p,plan,selected,pick,set,record,planning,replan,dirty,overwrite}:
 {p:Program;plan:Plan|null;selected:number;pick:(i:number)=>void;set:(p:Program,i?:number)=>void;record:()=>void;planning:boolean;replan:()=>void;dirty:boolean;overwrite:()=>void}){
  const held=useRef(-1);
  const [dest,Drop]=useState(-1);
  const seq=useRef<HTMLDivElement>(null);
  const reorder=(a:number,b:number)=>{
    if(a<0||b<0||a===b||a>=p.points.length||b>=p.points.length)return;
    const points=p.points.slice();
    points.splice(b,0,points.splice(a,1)[0]);
    set({...p,points},b);
  };
  function reset(){held.current=-1;Drop(-1)}
  function drag(e:React.PointerEvent<HTMLButtonElement>){
    if(held.current<0)return;
    const pane=seq.current?.parentElement;
    if(pane){
      const r=pane.getBoundingClientRect();
      if(e.clientY<r.top+32)pane.scrollTop-=14;
      if(e.clientY>r.bottom-32)pane.scrollTop+=14;
    }
    const rows=Array.from(seq.current?.querySelectorAll(".item")??[]);
    const idx=rows.findIndex(m=>e.clientY<m.getBoundingClientRect().bottom);
    Drop(idx<0?rows.length-1:idx)
  }
  function move(i:number,d:number){
    const pts=p.points.slice(),j=i+d;
    if(j<0||j>=pts.length)return;
    [pts[i],pts[j]]=[pts[j],pts[i]];
    set({...p,points:pts},j);
  }
  return <>
    <div className="top-inspector"><div className="row title-row"><h2>示教序列</h2><button className="text-btn accent" onClick={record}><Plus/>新增点位</button></div></div>
    <div className="inscroll">
      <div className="seq-list" ref={seq}>
        {p.points.map((a,i)=><div key={i} className={"item"+(i===selected?" selected":"")+(held.current===i?" carrying":"")+
          (dest===i&&held.current!==i?(i<held.current?" before":" after"):"")}>
          <button type="button" title="拖动调整顺序，或使用上下方向键" className="sort-grip" aria-label={"移动点位 "+(i+1)}
            onKeyDown={e=>{
              if(e.key==="ArrowUp"||e.key==="ArrowDown"){
                e.preventDefault();e.stopPropagation();
                const at=i+(e.key==="ArrowUp"?-1:1);reorder(i,at);
                (seq.current?.querySelectorAll<HTMLButtonElement>(".sort-grip")[at])?.focus()
              }
            }}
            onPointerDown={e=>{if(e.button!==0)return;held.current=i;e.currentTarget.setPointerCapture(e.pointerId);Drop(i)}}
            onPointerMove={drag}
            onPointerUp={e=>{if(held.current>=0){reorder(held.current,dest);reset()}}}
            onPointerCancel={reset} onLostPointerCapture={reset}>
            <GripVertical/>
          </button>
          <button className="pick" onClick={()=>pick(i)} title={"跳转至 "+a.name}>
            <MiniArm q={a.q}/>
            <span><b>P{String(i+1).padStart(2,"0")}</b> {a.name}<small>{plan?timeLabel(plan.marks[i]):"待规划"} · {round(a.gap,1)} mm</small></span>
            <ChevronRight/>
          </button>
          {i===selected&&<div className="item-actions">
            <input aria-label="点位名称" key={a.name} maxLength={40} defaultValue={a.name} onKeyDown={e=>{if(e.key==="Enter")e.currentTarget.blur()}} onBlur={e=>{
              const name=e.target.value.trim();
              if(name&&name!==a.name)set({...p,points:p.points.map((b,j)=>j===i?{...a,name}:b)},i);
              else e.target.value=a.name;
            }}/>
            <ToolButton label="上移点位" onClick={()=>move(i,-1)} disabled={i===0}><ArrowUp/></ToolButton>
            <ToolButton label="下移点位" onClick={()=>move(i,1)} disabled={i===p.points.length-1}><ArrowDown/></ToolButton>
            <ToolButton label="删除点位" disabled={p.points.length===1} onClick={()=>set({...p,points:p.points.filter((_,j)=>j!==i)},Math.max(0,i-1))}><Trash2/></ToolButton>
          </div>}
        </div>)}
      </div>
      <div className="subpanel">
        <div className="row title-row"><h3>关节速度上限</h3><Numeric value={p.speed} change={v=>set({...p,speed:v})} label="关节速度" min={1} max={20} unit="°/s" places={1}/></div>
        <Slider value={p.speed} label="速度滑杆" min={1} max={20} step={1} onChange={v=>set({...p,speed:v})}/>
      </div>
      <div className="subpanel">
        <h3>规划方式</h3>
        <div className="seg small">
          <button className={p.engine==="local"?"selected":""} onClick={()=>set({...p,engine:"local"})}>本地插值</button>
          <button className={p.engine==="moveit"?"selected":""} onClick={()=>set({...p,engine:"moveit"})}>MoveIt 2</button>
        </div>
        <p className="note">{p.engine==="local"?"各关节同步起停，按离散采样检查碰撞。遇到障碍物时需手动调整点位。":"由 Ubuntu 后台计算绕障路径。当前规划模型要求所有点位的夹爪开口为 25 mm。"}</p>
        {p.engine==="moveit"&&p.points.some(a=>a.gap!==25)&&<button className="secondary wide" onClick={()=>set({...p,points:p.points.map(a=>({...a,gap:25}))})}>统一调整为 25 mm</button>}
        {plan&&<div className="check-summary"><CircleCheck/>{plan.checked} 个采样位置未发现包络重叠</div>}
      </div>
    </div>
    <div className="action-foot"><div className="row">{dirty&&selected>=0&&<button className="secondary" onClick={overwrite}><ArrowDownToLine/>更新点位</button>}
      <button className="primary" onClick={replan} disabled={planning||p.points.length<2||dirty}>{planning?<LoaderCircle className="spin"/>:<Route/>}{planning?"正在规划":p.engine==="moveit"?"用 MoveIt 2 规划":"重新计算轨迹"}</button>
    </div></div>
  </>
}

export function ScenePanel({boxes,active,select,setBoxes}:{boxes:BoxSpec[];active:number;select:(i:number)=>void;setBoxes:(b:BoxSpec[],sel:number)=>void}){
  const item=boxes[active];
  function update(part:Partial<BoxSpec>){
    setBoxes(boxes.map((b,j)=>j===active?{...b,...part}:b),active);
  }
  return <>
    <div className="top-inspector"><div className="row title-row"><h2>场景编辑</h2>
      <button className="text-btn accent" disabled={boxes.length>=12} onClick={()=>{
        const next={name:"方块 "+(boxes.length+1),center:[200,140-(boxes.length%5)*70,30],size:[60,60,60]};
        setBoxes([...boxes,next],boxes.length)
      }}><Plus/> 方块</button>
    </div></div>
    <div className="inscroll">
      <div className="scene-list"><button onClick={()=>select(-1)} className={active<0?"selected":""}><Box/>Dummy V2B <span>基座固定</span></button>
        {boxes.map((b,i)=><button key={i} onClick={()=>select(i)} className={active===i?"selected":""}><Box/>{b.name}<span>{b.size.map(n=>round(n,0)).join(" × ")}</span></button>)}
      </div>
      {item?<div className="box-control">
        <div className="row title-row"><input aria-label="物体名称" key={active+"-"+item.name} maxLength={40} defaultValue={item.name}
            onKeyDown={e=>{if(e.key==="Enter")e.currentTarget.blur()}} onBlur={e=>{
              const name=e.target.value.trim();if(name&&name!==item.name)update({name});else e.target.value=item.name;
            }}/>
          <ToolButton label="删除障碍物" onClick={()=>setBoxes(boxes.filter((_,j)=>j!==active),-1)}><Trash2/></ToolButton></div>
        <div className="row title-row micro">中心坐标<span>mm</span></div>
        <Triple label="物体中心" v={item.center} onChange={center=>update({center})}/>
        <div className="row title-row micro">尺寸<span>mm</span></div>
        <Triple label="物体尺寸" min={1} max={1500} v={item.size} onChange={size=>update({size})}/>
        <button className="secondary wide" onClick={()=>update({center:[item.center[0],item.center[1],item.size[2]/2]})}><ArrowDownToLine/>贴合桌面</button>
      </div>:<div className="empty"><Shapes/><h3>{boxes.length?"选择要移动的物体":"添加场景障碍物"}</h3>
        <p>用右上角的「＋ 方块」添加长方体。选中后可拖动坐标轴，也可输入精确尺寸。</p></div>}
      <div className="subpanel"><h3>碰撞检查</h3><p className="note">桌面高度为 Z = 0 mm。方块会同时交给本地检查和 MoveIt 规划。修改场景后需重新检查轨迹。</p></div>
    </div>
  </>
}

function PythonLines({text}:{text:string}){
  return <>{text.split("\n").map((line,n)=>
    <div className="syntax-line" key={n}><i>{n+1}</i><code>{line.split(/("(?:[^"\\]|\\.)*"|\b(?:from|import|with|as|True|False|print|None)\b|\bDummy\b|\.[a-zA-Z_]\w*|\b\d+(?:\.\d+)?)/g)
      .map((token,j)=>j%2?<span key={j} className={token.startsWith('"')?"string":token==="Dummy"?"factory":token.startsWith(".")?"call":/^\d/.test(token)?"number":"keyword"}>{token}</span>:token)}
      {line.length===0?" ":null}</code></div>
  )}</>
}
export function PythonPanel({p,toast}:{p:Program;toast:(s:string)=>void}){
  const [read,Read]=useState(false);
  const [cameras,Cameras]=useState(false);
  const [large,Large]=useState(false);
  const syntax=useRef<HTMLDivElement>(null);
  React.useEffect(()=>{
    const escape=(e:KeyboardEvent)=>{if(e.key==="Escape")Large(false)};
    window.addEventListener("keydown",escape);
    return ()=>window.removeEventListener("keydown",escape)
  },[]);
  const port=location.port==="8792"?"":", port="+parseInt(location.port,10);
  const code=read?[
    "from dummy_studio import Dummy","",
    'with Dummy(mode="observe"'+port+') as arm:',
    ...(cameras?["    arm.connect(cameras=True)"]:[]),
    '    s = arm.get_state()["sample"]',
    '    print(s["source"], s["q"])',
    '    print(s["pose"]["tcp"])',
    '    print(s["temperature_c"])',
    ...(cameras?["","    pair = arm.get_cameras(","        synchronized=True)",'    print(pair["pair"]["q"])',
      '    top = pair["top"]','    wrist = pair["wrist"]']:[]),""
  ].join("\n"):asPython(p);
  const area=useRef<HTMLTextAreaElement>(null);
  useLayoutEffect(()=>{if(syntax.current){syntax.current.scrollTop=0;syntax.current.scrollLeft=0}},[code]);
  async function copy(){
    try{await navigator.clipboard.writeText(code);toast("Python 代码已复制")}
    catch{area.current?.select();toast(document.execCommand("copy")?"Python 代码已复制":"已选中代码，请按 Ctrl+C 复制")}
  }
  async function save(){
    try{download(read?"observe.py":"demo.py",await standalone(code),"text/plain;charset=utf-8")}
    catch(e){toast(e instanceof Error?e.message:"导出失败")}
  }
  return <>
    <div className="top-inspector"><div className="row title-row"><h2>Python 脚本</h2><button className="text-btn accent" onClick={copy}><Copy/>复制</button></div>
      <div className="seg"><button className={!read?"selected":""} onClick={()=>Read(false)}>仿真预演</button><button className={read?"selected":""} onClick={()=>Read(true)}>只读观测</button></div>
    </div>
    <div className="inscroll script-panel">
      {read?<><p className="note">脚本运行时读取六轴、主控温度和法兰位姿。默认不打开镜头，也不改变设备电源状态。</p>
        <button className="inline-toggle" aria-pressed={cameras} onClick={()=>Cameras(!cameras)}>脚本中启用双相机<i className={cameras?"toggle checked":"toggle"}/></button>
        {cameras&&<p className="fineprint">仅接收已配齐姿态的两张 JPEG。两台 K230 需要提前处于工作状态。</p>}</>:
        <p className="note">已记录 {p.points.length} 个点位和 {p.boxes.length} 个障碍物。导出的文件自带 Python 客户端，保持上位机开启即可在任意目录运行。</p>}
      {large&&<button className="script-backdrop" aria-label="关闭脚本预览" onClick={()=>Large(false)}/>}
      <div className={"script"+(large?" big-script":"")}>
        <div className="row"><FileCode/> {read?"observe.py":"demo.py"} <span>{read?"只读":"仿真"}</span>
          {large&&<ToolButton label="复制当前脚本" onClick={copy}><Copy/></ToolButton>}
          <ToolButton label={large?"收起脚本":"展开脚本"} onClick={()=>Large(!large)}>{large?<Minimize2/>:<Maximize2/>}</ToolButton>
        </div>
        <div ref={syntax} className="syntax" tabIndex={0} aria-label="Python 代码预览"><PythonLines text={code}/></div>
        <textarea ref={area} className="raw-script" value={code} tabIndex={-1} readOnly aria-label="生成的 Python 脚本" wrap="off" spellCheck={false}/>
        {large&&<button className="primary" onClick={save}><Download/>导出 Python 文件</button>}
      </div>
      <div className="code-info"><Terminal/>127.0.0.1:{location.port}</div>
      <p className="note">复制的代码片段使用本地 SDK，可在 DummyStudioX 目录直接调用。导出的文件已包含客户端。</p>
    </div>
    <div className="action-foot"><button className="primary wide" onClick={save}><Download/>导出 Python 文件</button></div>
  </>
}

export function StageTools({mode,change,view,frame,flags,setFlags,full,maximize,box,inspect=false}:{inspect?:boolean;mode:Mode;change:(m:Mode)=>void;view:string;frame:(v:ViewName,fit?:boolean)=>void;flags:Flags;setFlags:(f:Flags)=>void;full:boolean;maximize:()=>void;box:boolean}){
  const [open,show]=useState<""|"view"|"layers">("");
  const labels={iso:"透视图",front:"正视图",side:"右视图",top:"俯视图",wrist:"腕部特写",base:"底座特写"};
  const opts:[keyof Flags,string][]=[["grid","地面网格"],["dial","底座方位刻度"],["probe","末端高度标记"],["axes","方向指示"],["path","末端轨迹"],["ghost","起始姿态叠影"],["camera","腕部相机"],["shadow","地面阴影"],["shell","浅色机身"],["fast","运动时简化网格"]];
  return <>
    {open&&<button className="outside" aria-label="关闭工具菜单" onClick={()=>show("")}/>}
    <div className={"view-select"+(open==="view"?" elevated":"")}>
      <button className="view-name" onClick={()=>show(open==="view"?"":"view")}><Box/>{view==="grasp"?"近景":labels[view as keyof typeof labels]||"自由视角"}<ChevronDown/></button>
      {open==="view"&&<div className="menu">{(Object.keys(labels) as (keyof typeof labels)[]).map(v=><React.Fragment key={v}>{v==="wrist"&&<hr/>}<button onClick={()=>{frame(v);show("")}}>{labels[v]}{view===v?<Check/>:v==="wrist"?<kbd>W</kbd>:v==="base"?<kbd>B</kbd>:null}</button></React.Fragment>)}</div>}
    </div>
    <div className={"tools"+(open==="layers"?" elevated":"")}>
      {!inspect&&<><ToolButton label="选择关节 · 1" pressed={!box&&mode==="select"} onClick={()=>change("select")}><MousePointer2/></ToolButton>
      <ToolButton label="平移末端 · 2" pressed={box||mode==="translate"} onClick={()=>change("translate")}><Move3D/></ToolButton>
      <ToolButton label="旋转末端 · 3" pressed={!box&&mode==="rotate"} onClick={()=>change("rotate")}><Rotate3D/></ToolButton>
      <hr/></>}
      <ToolButton label="适应窗口 · F" onClick={()=>frame("iso",true)}><Scan/></ToolButton>
      <ToolButton label="显示末端轨迹 · T" pressed={flags.path} onClick={()=>setFlags({...flags,path:!flags.path})}><Route/></ToolButton>
      <ToolButton label="视图图层" pressed={open==="layers"} onClick={()=>show(open==="layers"?"":"layers")}><Layers3/></ToolButton>
      {open==="layers"&&<div className="menu layers">{opts.filter(([key])=>!inspect||!["ghost","probe"].includes(key)).map(([k,n])=><button key={k} onClick={()=>setFlags({...flags,[k]:!flags[k]})} aria-pressed={flags[k]}>{n}<i className={"toggle"+(flags[k]?" checked":"")}/></button>)}</div>}
    </div>
    <ToolButton extra="expand" label={full?"还原界面":"专注视图"} onClick={maximize}>{full?<Minimize/>:<Maximize/>}</ToolButton>
    <div className="compass" hidden={!flags.axes}>
      {(["X","Y","Z"] as const).map((n,i)=><button key={n} className={"compass-"+n} onClick={()=>frame((["side","front","top"] as const)[i])} title={"沿 "+n+" 轴观察"}><i/>{n}</button>)}
    </div>
  </>
}

export const phases:Record<string,string>={idle:"未启动",boot:"正在启动 Ubuntu",ssh:"正在连接 Ubuntu",loading:"加载 MoveIt 2",ready:"规划服务就绪",planning:"正在规划",error:"连接失败"};
export function RosPanel({ros,start,stop,attach}:{ros:RosInfo;start:()=>void;stop:()=>void;attach:()=>void}){
  const online=ros.phase==="ready"||ros.phase==="planning";
  const waiting=["boot","ssh","loading"].includes(ros.phase);
  return <aside className="menu ros-panel right">
    <h3><span className={"dot"+(online?" good":"")}/>ROS 2 Humble</h3>
    <div className="row title-row"><b>{ros.attached?"Ubuntu · 仅 SSH":ros.backend==="vm"?"Ubuntu · SwitchPi_dummy":"Ubuntu 本机"}</b><em>{phases[ros.phase]}</em></div>
    <p>{ros.note|| (ros.backend==="vm"?"只在需要规划时启动 Ubuntu。冷启动可能需要数分钟，可先编辑点位。":"直接调用本机已构建的 ROS 2 工作区。")}</p>
    <p>仅规划 · 未接入实机控制</p>
    {ros.owned&&<p>本次启动的无窗口虚拟机会在退出时收到正常关机请求。</p>}
    {online||waiting?<button className="secondary wide" onClick={stop}>{waiting?"取消启动":ros.owned?"断开并关闭本次后台":"断开规划服务"}</button>:
      <><button className="primary wide" onClick={start}><Cable/>启动 MoveIt 2</button>
        {ros.backend==="vm"&&!ros.owned&&<button className="secondary wide" title="只使用已配置的本机 SSH，不管理虚拟机电源" onClick={attach}><Workflow/>连接已启动的 Ubuntu</button>}</>}
  </aside>
}
