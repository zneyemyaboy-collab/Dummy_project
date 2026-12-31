import type {Mode,Tool,Program,Waypoint,Plan,BoxSpec} from './model';
import type {Observer,Measure} from './observe';
import type {Trial} from './trial';

export type PageKey="pose"|"tcp"|"teach"|"observe"|"trial";
export type TrialFrame={
  title:string;kind:string;duration:number;clock:number;index:number;count:number;
  pending:boolean;playing:boolean;running:boolean;compare:boolean;
  pose:Waypoint;measured?:Waypoint;boxes:BoxSpec[];alertAxis:number;detail:string;
};
export type MobileCommand={
  type:"command";action:string;id:number;i?:number;value?:number|string|boolean;end?:boolean;
  sent:number;revision?:number;selected?:number;
};
export type MirrorSample=Pick<Measure,"q"|"source"|"number"|"enabled"|"fault"|"temperature_c"|"limit_axes"|"hz"> & {stamp:number};
export type MirrorPair={id:number;mid:number;skew:number;fps:number[];q:number[]|null};
export type ControlState={
  page:PageKey; pt:Waypoint; pinned:number; increment:number; tool:Tool; locked:boolean;
  selected:number; draft:boolean; collision:string[]|null; notice:string;
  planning:boolean; playing:boolean; time:number; loop:boolean; rate:number;
  canUndo:boolean; canRedo:boolean; blocked:string;path:boolean;trial?:TrialFrame;
  obs:{phase:string;sample:MirrorSample|null;pair:MirrorPair|null;history:number;count:number;
    running:boolean;enabled:boolean;overlay:boolean;sync:boolean;mode:string;temps:(number|null)[]};
};
export type Catalog={p:Program;marks:number[];track:Plan|null;revision:number};
export type SharedState=ControlState & Catalog & {ack:number;now:number};
export type DeskData=Omit<ControlState,"page"|"obs"|"trial"> & {page:string;mode:Mode;p:Program;plan:Plan|null;observe:Observer;trial?:Trial};
// 图层只需折线。保留所有示教点，播放时仍以电脑每一帧的精确姿态为准。
export function pathPreview(plan:Plan|null):Plan|null{
  if(!plan)return null;
  const marks=new Set(plan.marks),jump=Math.ceil(plan.rows.length/116)||1;
  const rows=plan.rows.filter((r,i)=>i%jump===0||marks.has(r[0]))
    .map(r=>r.map((x,i)=>i?+x.toFixed(3):x));
  return {...plan,rows};
}
// 只转发虚拟试验台的显示状态，设备会话、试验参数和指令函数均留在电脑。
function trialFrame(t:Trial):TrialFrame{
  const {pose,measured,boxes,compare,alertAxis}=t.stage;
  const detail=t.reviewOpen?"电脑正在查看历史复核":t.kind==="report"&&t.report?
    (t.report.ok?"虚拟预检通过":t.report.issues.length+" 项未通过"+(t.at&&t.hit?" · "+t.hit.label:"")):
    t.running?"仿真运行中":t.kind==="plane"?"顶视复核请看电脑":t.pending?"载入轨迹中":"离线仿真";
  return {title:t.title||"虚拟试验台",kind:t.kind,duration:t.duration,clock:t.clock,index:t.index,count:t.rows.length,
    pending:t.pending||t.reviewOpen,playing:t.playing,running:t.running,pose,measured,boxes,compare,alertAxis,detail};
}
export function snapshot({page,mode,p,plan,observe:o,trial,...state}:DeskData):ControlState{
  const {sample:s,phase,pair,boards}=o.data;
  const stamp=(s as (Measure&{received_ns?:number})|null)?.received_ns;
  return {...state,
    pt:{...state.pt,q:state.pt.q.map(v=>+v.toFixed(5))},
    page:trial?"trial":page==="observe"?"observe":page==="teach"?"teach":page==="pose"&&mode!=="select"?"tcp":"pose",
    trial:trial?trialFrame(trial):undefined,
    obs:{phase,mode:o.data.mode,enabled:o.active||o.pending,history:o.historical?o.record:-1,
      count:o.config?.history.rows.length??0,running:o.running,overlay:o.overlay,sync:o.synchronized,
      temps:[boards.top?.temp_c??null,boards.wrist?.temp_c??null],
      sample:s?{q:s.q,number:s.number,source:s.source,stamp:stamp?stamp/1e6:0,enabled:s.enabled,fault:s.fault,
        temperature_c:s.temperature_c,limit_axes:s.limit_axes,hz:s.hz}:null,
      pair:pair&&page==="observe"?{id:pair.id,mid:(pair as typeof pair&{mid_ns:number}).mid_ns,skew:pair.skew_ms,
        fps:[pair.top.fps,pair.wrist.fps],q:pair.q}:null}
  };
}
