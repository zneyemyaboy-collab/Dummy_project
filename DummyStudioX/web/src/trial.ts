import {useEffect,useRef,useState,useMemo} from "react";
import {api,BoxSpec,crop,download,Plan,Program,Waypoint} from "./model";

export const sourceNames={program:"当前示教",cycle:"六轴往返",moveit:"MoveIt 小行程",fast:"小行程超速",detour:"绕障记录"};
export const labNames={grasp:"视觉抓取",plane:"顶视复核",recovery:"分段回收",policy:"ACT 对比"};
export const phases={sleep:"休眠",idle:"已失能",ready:"已使能",running:"运行中",stopping:"停止中",locked:"急停锁定",fault:"故障"};
export const faults={none:"正常运行",freeze:"冻结反馈",delay:"延迟 175 ms",bad_ack:"错误应答",stale:"反馈过期",watchdog:"看门狗超时"};
export const modes={audit:"轨迹预检",control:"虚拟控制",lab:"实验室"};
export type Mode=keyof typeof modes;
export type Source=keyof typeof sourceNames;
export type Fault=keyof typeof faults;
export type Experiment=keyof typeof labNames;
export type Issue={code:string;axis:number|null;label:string;unit:string;first:number;first_value:number|null;
  limit:number|null;peak:number;peak_time:number;hits:number;last:number;detail:string;windows:number[][]};
type AxisInfo={axis:number;travel:number;travel_time:number;velocity:number;velocity_time:number;
  acceleration:number;acceleration_time:number};
type Report={id:string;name:string;rows:number[][];boxes:BoxSpec[];ok:boolean;issues:Issue[];axes:AxisInfo[];
  first:Issue|null;limits:Record<string,number>;travel:number;speed:number;accel:number;duration:number;checked:number;count:number;
  retime:number|null;candidate_seconds:number|null;scale:number;driver_reason:string;before?:{seconds:number;speed:number;accel:number}};
type Receipt={name:string;status:"success"|"cancelled"|"locked"|"fault";confirmed:boolean;reason:string;commands:number;
  stop_requests:number;scenario:Fault;duration:number;peak:number;final:number[];injected:boolean};
type State={phase:keyof typeof phases;q:number[];gap:number;trace_gap:number;planned:number;origin:number[];run_id:number;trace_start:number;trace:number[][];
  total:number;receipt:Receipt|null;events:{at:string;message:string}[];problem:string;blockers:string[];report_id:string|null;boxes:BoxSpec[]};
type Session={key:string;state:State;last_record:{q:number[];at:string;limit_axes:number[];start_axes:number[];rest_delta:number[]}};
type Series={rows:number[][]};
type Kind="grip"|"open"|"slip";
export type Shape={x:number;y:number;mode:Kind;grams:number};
export type Grasp=Series & {start:number[];goal:number[];side:number;grams:number;mode:Kind;dt:number;steps:number;engine:string;version:string;lift_goal?:number;
  friction:number;vision:{pixel:number[];xy:number[];error:number;bbox:number[]};stages:string[];times:number[];
  metrics:{placed:boolean;error:number;lift:number;peak:number;bilateral_ms:number;peak_N:number;unexpected:string[]}};
type PlaneFrame={file:string;n:number;marks:number[][];peak:number;rms:number;p95:number};
type Plane={version:string;frames:PlaneFrame[];n:number;rms:number;p95:number;peak:number;opencv:string};
type Gate={checked:number;refused:number;at:string;traces:number;peak_error_deg:number;
  axis:{axis:number;lo:number;hi:number;latest:number;min:number;max:number;denied:number;outside_model:number}[];
  cases:{title:string;reason:string;t:number;valid:number;latched:boolean}[]};
type Diagnostics={ran_at:string;passed:number;count:number;elapsed:number;version:string;items:{name:string;detail:string;ok:boolean;ms:number}[]};
type Metric={mae:number[];p95:number[];peak_deg:number;mean_deg:number;hold_deg:number;gripper_mae:number};
type Score={n:number;metrics:Metric;recent_metrics?:Metric;direct_metrics?:Metric};
type Episode=Series & Score & {name:string;seconds:number;info_steps:number;recent?:number[][];direct?:number[][]};
type Policy=Score & {epoch:number;lead:number;episodes:Episode[];fps:number;latency_ms:number[]};
type Cases={can_compute:boolean;cases:Grasp[]};
type Library={grasp?:Cases;recovery?:Series;plane?:Plane;policy?:Policy};
export type Variant="default"|"recent"|"direct";
const empty:number[][]=[];
const noBoxes:BoxSpec[]=[];
const sleepPose=[0,-75,180,0,0,0];
const describe=(e:unknown)=>e instanceof Error?e.message:String(e);
const last=(rows:number[][])=>rows[rows.length-1]?.[0]||0;
const busy=(s?:State|null)=>s?.phase==="running"||s?.phase==="stopping";
export function indexAt(rows:number[][],t:number){
  let i=0,j=rows.length;
  while(i+1<j){const m=(i+j)>>1;if(rows[m][0]<=t+.000001)i=m;else j=m}
  return i;
}
function close(key:string){
  void fetch("/api/bench/close",{method:"POST",headers:{"Content-Type":"application/json","X-Dummy-Studio":"1"},
    body:JSON.stringify({key}),keepalive:true}).catch(()=>{});
}
function normalize(rows:number[][],kind:"report"|"policy"|"twin"|"grasp"|"recovery",gap=25,alternate?:number[][]){
  // 统一为 秒 / 目标六轴 / 对照六轴 / 目标与实得开口。ACT 夹爪是未标定的标量，模型固定 25 mm。
  if(kind==="grasp")return rows;
  return rows.map((r,i)=>{
    if(kind==="report")return [...r.slice(0,7),...r.slice(1,7),r[7],r[7]];
    if(kind==="policy")return [...r.slice(0,7),...(alternate?.[i]?.slice(0,6)??r.slice(8,14)),25,25,r[7],alternate?.[i]?.[6]??r[14]];
    return [...r.slice(0,13),gap,gap,...r.slice(13)];
  });
}
export function useTrial(active:boolean,program:Program,plan:Plan|null){
  const [mode,setMode]=useState<Mode>("audit"),[source,setSource]=useState<Source>("program");
  const [lastRecord,record]=useState<Session["last_record"]>(),[report,reportSet]=useState<Report>();
  const [state,stateSet]=useState<State>(),[error,fail]=useState(""),[pending,wait]=useState(false);
  const [fault,setFault]=useState<Fault>("none"),[step,setStep]=useState(.5),[issue,setIssue]=useState(-1);
  const [axis,setAxis]=useState(0),[clock,setTime]=useState(0),[playing,play]=useState(false);
  const [speed,setSpeed]=useState(1),[compare,setCompare]=useState(true),[diff,setDiff]=useState(false);
  const [lab,setLab]=useState<Experiment>("grasp"),[store,setStore]=useState<Library>({});
  const [caseId,caseSet]=useState(0),[episodeId,episodeSet]=useState(0),[frameId,setFrame]=useState(0);
  const [variant,variantSet]=useState<Variant>("default");
  const [custom,update]=useState<Grasp>(),[shape,edit]=useState<Shape>({mode:"grip",x:195,y:-55,grams:35});
  const [generation,reopen]=useState(0);
  const session=useRef(""),generationId=useRef(0),job=useRef(0),inflight=useRef(false);
  const running=busy(state);
  const [review,reviewSet]=useState(false);
  const [gate,gateSet]=useState<Gate>(),[reviewOpen,openReview]=useState(false);
  const [checkOpen,showCheck]=useState(false),[checking,checkNow]=useState(false),[checkResult,results]=useState<Diagnostics>(),[checkError,failure]=useState("");
  const [showPath,pathSet]=useState(true);
  const ref=useRef(state);ref.current=state;
  const synchronize=(s:State)=>{
    const before=ref.current;
    if(s.trace_start&&before&&s.run_id===before.run_id)s.trace=[...before.trace.slice(0,s.trace_start),...s.trace];
    ref.current=s;stateSet(s);
    if(busy(s)||busy(before))setTime(last(s.trace));
  };
  const reset=()=>{setTime(0);play(false);fail("");reviewSet(false)};
  async function inspect(next:Source,retime=false,key=session.current){
    if(!key||busy(ref.current))return;
    const id=++job.current;
    setSource(next);wait(true);reset();setIssue(-1);reportSet(undefined);setDiff(false);
    try{
      const req=next==="program"?{program,plan:program.engine==="moveit"?plan:undefined}:{};
      const r=await api<Report>("bench/inspect",{key,source:next,retime,...req});
      const st=await api<State>("bench/status",{key});
      if(job.current!==id||session.current!==key)return;
      reportSet(r);synchronize(st);setAxis((r.first?.axis??1)-1);
      if(r.first){setIssue(0);setTime(r.first.first)}
    }catch(e){if(job.current===id)fail(describe(e))}
    finally{if(job.current===id)wait(false)}
  }
  useEffect(()=>{
    if(!active)return;
    const version=++generationId.current;
    let gone=false;
    openReview(false);showCheck(false);
    void api<Gate>("lab/replay",{name:"gate"}).then(v=>{if(!gone)gateSet(v)}).catch(e=>{if(!gone)fail(describe(e))});
    setMode("audit");setFault("none");setSource("program");setDiff(false);setCompare(true);pathSet(true);
    stateSet(undefined);ref.current=undefined;record(undefined);reportSet(undefined);setIssue(-1);setSpeed(1);reset();wait(true);
    void api<Session>("bench/open",{}).then(s=>{
      if(gone||version!==generationId.current){close(s.key);return}
      session.current=s.key;record(s.last_record);synchronize(s.state);void inspect("program",false,s.key)
    }).catch(e=>{if(!gone){fail(describe(e));wait(false)}});
    function leave(){
      gone=true;generationId.current++;job.current++;inflight.current=false;
      if(session.current)close(session.current);
      session.current="";
    }
    function visibility(){
      if(document.hidden){
        play(false);
        if(busy(ref.current)&&session.current)void command("stop");
      }
    }
    window.addEventListener("pagehide",leave);
    document.addEventListener("visibilitychange",visibility);
    return ()=>{leave();play(false);window.removeEventListener("pagehide",leave);document.removeEventListener("visibilitychange",visibility)}
  },[active,generation]);
  async function command(op:string,extra:Record<string,unknown>={}){
    const priority=["halt","stop","disable"].includes(op);
    if(!session.current||((inflight.current||pending)&&!priority))return;
    const key=session.current,id=++job.current;
    inflight.current=true;wait(true);fail("");play(false);reviewSet(false);
    if(op==="jog")setAxis(Number(extra.axis)-1);
    if(op==="load"||op==="run"||op==="jog")setTime(0);
    try{
      const opts=op==="run"?{id:report?.id,fault}:op==="load"?{id:report?.id}:{};
      const s=await api<State>("bench/command",{key,op,...opts,...extra});
      if(id===job.current&&key===session.current){
        synchronize(s);
        if(!busy(s))setTime(last(s.trace));
      }
    }catch(e){if(id===job.current)fail(describe(e))}
    finally{if(id===job.current){inflight.current=false;wait(false)}}
  }
  useEffect(()=>{
    if(!active||!session.current)return;
    const key=session.current;
    let disposed=false,handle=0;
    async function poll(){
      const s=ref.current,id=job.current;
      try{
        const res=await api<State>("bench/status",{key,since:s?.total||0,run_id:s?.run_id});
        if(!disposed&&key===session.current&&id===job.current&&!inflight.current){
          if(busy(s)||busy(res)||res.total!==s?.total||res.phase!==s?.phase)synchronize(res);
        }
      }catch(e){if(!disposed)fail(describe(e))}
      if(!disposed)handle=window.setTimeout(poll,busy(ref.current)?46:60000)
    }
    handle=window.setTimeout(poll,running?12:60000);
    return ()=>{disposed=true;clearTimeout(handle)}
  },[active,running,state?.run_id,generation,pending]);

  const grasp=caseId<0?custom:store.grasp?.cases[caseId];
  async function check(){
    if(running)return;
    play(false);openReview(true);showCheck(true);
    if(checking)return;
    checkNow(true);failure("");results(undefined);
    try{results(await api<Diagnostics>("lab/check",{}))}
    catch(e){failure(describe(e))}
    finally{checkNow(false)}
  }
  const policy=store.policy;
  const episode=policy?.episodes[episodeId];
  const grade=(ep:Score)=>variant==="recent"&&ep.recent_metrics?ep.recent_metrics:variant==="direct"&&ep.direct_metrics?ep.direct_metrics:ep.metrics;
  async function openLab(next:Experiment){
    reset();setMode("lab");setLab(next);setCompare(next!=="grasp");setDiff(false);setAxis(next==="recovery"?1:2);
    if(store[next])return;
    const id=++job.current;wait(true);
    try{
      const data=await api<Library[Experiment]>("lab/replay",{name:next});
      if(id===job.current)setStore(v=>({...v,[next]:data}))
    }catch(e){if(id===job.current)fail(describe(e))}
    finally{if(id===job.current)wait(false)}
  }
  async function compute(){
    if(!store.grasp?.can_compute||pending)return;
    const id=++job.current;
    wait(true);play(false);fail("");
    try{
      const g=await api<Grasp>("lab/grasp",shape);
      if(id===job.current){reset();update(g);caseSet(-1)}
    }catch(e){if(id===job.current)fail(describe(e))}
    finally{if(id===job.current)wait(false)}
  }
  function pickCase(i:number){
    reset();caseSet(i);
    const g=i<0?custom:store.grasp?.cases[i];
    if(g)edit({x:g.start[0],y:g.start[1],grams:g.grams,mode:g.mode});
  }
  function pickEpisode(i:number){reset();episodeSet(i)}
  function pickVariant(v:Variant){variantSet(v);play(false)}
  function switchTo(v:Mode){
    if(busy(ref.current)||pending)return;
    if(v==="lab"){void openLab(lab);return}
    reset();setMode(v);setDiff(false);setCompare(true);
    if(v==="audit")setTime(report?.issues[issue]?.first||0);
    if(v==="control")setTime(last(state?.trace||empty));
  }
  const kind=mode==="audit"?"report":mode==="control"?"twin":lab;
  const rows=useMemo(()=>{
    switch(kind){
      case "report":return normalize(report?.rows||empty,"report");
      case "twin":return normalize(state?.trace||empty,"twin",state?.trace_gap);
      case "policy":return normalize(episode?.rows||empty,"policy",25,variant==="default"?undefined:episode?.[variant]);
      case "plane":return empty;
      case "grasp":return grasp?.rows||empty;
      case "recovery":return normalize(store.recovery?.rows||empty,"recovery");
    }
  },[kind,report,state?.trace,state?.trace_gap,episode,variant,grasp,store.recovery]);
  const duration=last(rows),index=indexAt(rows,clock),row=rows[index];
  const seek=(t:number)=>{
    if(running)return;
    play(false);setTime(crop(t,0,duration));if(mode==="control")reviewSet(true);
  };
  const toggle=()=>{
    if(running||!duration)return;
    if(clock>=duration)setTime(0);
    if(mode==="control")reviewSet(true);
    play(!playing)
  };
  useEffect(()=>{
    if(!active||!playing||running)return;
    let h=0,previous=performance.now(),value=clock;
    const tick=(now:number)=>{
      value=Math.min(duration,value+Math.max(0,Math.min(.18,(now-previous)/1000))*speed);
      previous=now;setTime(value);
      if(value>=duration)play(false);else h=requestAnimationFrame(tick)
    };
    h=requestAnimationFrame(tick);
    return ()=>cancelAnimationFrame(h)
  },[active,playing,running,speed,duration]);
  function focus(i:number,peak=false){
    const entry=report?.issues[i];
    if(!entry)return;
    setIssue(i);if(entry.axis)setAxis(entry.axis-1);seek(peak?entry.peak_time:entry.first)
  }
  const hit=kind==="report"?report?.issues[issue]:undefined;
  const at=!!hit&&hit.windows.some(([from,to])=>clock>=from-1e-6&&clock<=to+1e-6);
  const trail=useMemo<Plan|null>(()=>{
    if(!rows.length||kind==="twin")return null;
    return {rows:rows.map(r=>[...r.slice(0,7),r[13]]),source:"local",marks:[0,last(rows)],checked:0}
  },[rows,kind]);
  const stage=useMemo(()=>{
    const body=kind==="twin"&&!review&&!running;
    const current=body?undefined:row;
    const pose:Waypoint=current?{q:current.slice(1,7),gap:current[13],name:"离线目标"}:
      {q:state?.q||sleepPose,gap:state?.gap??25,name:"虚拟台架"};
    const measured:Waypoint|undefined=current&&kind!=="report"?{q:current.slice(7,13),gap:current[14],name:"离线对照"}:undefined;
    let boxes=kind==="report"?report?.boxes||noBoxes:kind==="twin"?state?.boxes||noBoxes:noBoxes;
    if(kind==="grasp"&&current&&grasp){
      boxes=[{name:"方块",center:current.slice(15,18),size:[grasp.side,grasp.side,grasp.side],rotation:current.slice(18,22),style:"cube"},
        {name:"落点",center:[...grasp.goal,.6],size:[47,47,1.2],style:"goal"}]
    }
    return {pose,measured,boxes,plan:trail,playing:playing||running,hot:at&&hit?.axis?hit.axis-1:-1,alertAxis:at&&hit?.axis?hit.axis-1:-1,
            collision:at&&hit?.code==="collision",compare};
  },[kind,review,running,row,state?.q,state?.gap,state?.boxes,report?.boxes,grasp,playing,trail,at,hit,compare]);
  const isTrace=kind!=="report"&&kind!=="plane";
  const title=kind==="report"?report?.name:kind==="twin"?state?.receipt?.name||"REF 控制器":labNames[lab];
  function save(csv=false){
    const tag="Dummy-"+kind;
    if(csv){
      const head=["s",...Array.from({length:6},(_,i)=>"target_J"+(i+1)+"_deg")];
      if(isTrace)head.push(...Array.from({length:6},(_,i)=>"comparison_J"+(i+1)+"_deg"));
      if(kind==="report")head.push("gap_mm");
      if(kind==="twin")head.push("target_gap_mm","model_gap_mm","flags","state");
      if(kind==="recovery")head.push("stage","confirmed");
      if(kind==="policy")head.push("grip_reference","grip_prediction");
      if(kind==="grasp")head.push("target_gap_mm","actual_gap_mm","x_mm","y_mm","z_mm","qw","qx","qy","qz","left_N","right_N","stage");
      const content=rows.map(r=>kind==="report"?[...r.slice(0,7),r[13]]:kind==="policy"||kind==="recovery"?[...r.slice(0,13),...r.slice(15)]:r);
      download(tag+".csv",[head,...content].map(r=>r.join(",")).join("\r\n"),"text/csv");return
    }
    const data=kind==="report"?report:kind==="twin"?{...state,trace_start:0}:kind==="plane"?store.plane:kind==="grasp"?grasp:
       kind==="policy"?{variant,episode,epoch:policy?.epoch}:store.recovery;
    download(tag+".json",JSON.stringify({kind,title,execution_allowed:false,data},null,2),"application/json")
  }
  return {active,mode,source,report,lastRecord,state,fault,setFault,step,setStep,issue,axis,setAxis,clock,playing,speed,setSpeed,
    gate,reviewOpen,checkOpen,checking,checkResult,checkError,check,openReview:(visible:boolean)=>{if(visible)play(false);openReview(visible);showCheck(false)},
    compare,setCompare,diff,setDiff,lab,store,caseId,episodeId,frameId,setFrame,custom,shape,edit,grasp,policy,episode,variant,grade,
    running,review,showPath,pathSet,pending,error,fail,openLab,compute,pickCase,pickEpisode,pickVariant,switchTo,inspect,command,
    kind,rows,duration,index,row,seek,toggle,focus,hit,at,stage,isTrace,title,save,restart:()=>reopen(g=>g+1),back:()=>{reviewSet(false);play(false);setTime(duration)}};
}
export type Trial=ReturnType<typeof useTrial>;
