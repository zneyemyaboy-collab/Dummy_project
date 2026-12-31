import React,{useState,useEffect,useRef,useLayoutEffect} from "react";
import {createRoot} from "react-dom/client";
import {
 Box,Route,ChevronDown,FilePlus2,FolderOpen,Download,RefreshCw,
 SlidersHorizontal,CodeXml,CircleHelp,LoaderCircle,Check,AlertTriangle,
 Shapes,Mouse,Move,Scan,Undo2,Redo2,Info,Rotate3D,PanelsTopLeft,X,WifiOff,
 CircleCheck, Ellipsis, File, BoxSelect, Save, Keyboard, ArrowRight, MousePointer2, MousePointerClick, Waypoints
} from "lucide-react";
import {ToolButton,PoseControl,Timeline} from "./controls";
import {StageTools,ScenePanel,Teach,PythonPanel,phases,RosPanel} from "./panels";
import {Model,Tool,Program,Waypoint,BoxSpec,Plan,Mode,Flags,ViewName,api,Info as StudioInfo,RosInfo,
  demo,getModel,transforms,xyz,atTime,defaultFlags,workPose,round,crop,uiNames,download} from "./model";
import {Viewport,Events} from "./viewport";
import {Radio,Sun,Moon,Network,Orbit,ShieldCheck,Activity,Focus,Radius,TriangleAlert} from "lucide-react";
import {initialTheme,applyTheme,JointDial,ToolReadout,axisTitles} from "./instruments";
import {useObservation,phaseLabel} from "./observe";
import {ObservePanel,CameraDock,HistoryBar} from "./Monitor";
import "./style.css";
import "./detail.css";
import "./observation.css";
import "./console.css";
import "./precision.css";
import "./workspace.css";
import {PhoneDock} from "./PhoneDock";
import type {MobileCommand} from "./phone-types";
import {Gauge} from "lucide-react";
import {useTrial} from "./trial";
import {TrialPanel} from "./TrialPanel";
import {TrialChart,TrialHud} from "./TrialView";
import {GateReview} from "./GateReview";
import "./trial.css";
import "./trial-view.css";
import "./roman.css";
applyTheme(initialTheme());

type Page="pose"|"observe"|"teach"|"scene"|"trial"|"python";
const tabs=[["pose","调姿",SlidersHorizontal],["observe","观测",Radio],["teach","示教",Route],["scene","场景",Shapes],["trial","试验台",Gauge],["python","Python",CodeXml]] as const;
const KEY="dummy.studio.x.project.v1";
const windowId=crypto.randomUUID();
const FLAGS="dummy.studio.x.flags.v1";
const err=(e:unknown)=>e instanceof Error?e.message:String(e);
const dialogs={demo:"载入示例",fresh:"新建序列",help:"操作指南"};
interface Preview {revision:number;task:Program;play:boolean;plan:Plan|null}
interface Initial {model:Model;program:Program;info:StudioInfo;flags:Flags;pose?:Waypoint;selected?:number;plan?:Plan}
interface Recording {task:Program;plan:Plan}
function projectData(program:Program,plan:Plan|null) {
  const withData={version:1,program,recording:plan?.source==="moveit"?plan:undefined};
  if(withData.recording&&new TextEncoder().encode(JSON.stringify(withData)).byteLength>230000)withData.recording=undefined;
  return withData;
}
interface RequestTarget {xyz:number[];rpy:number[]|null;end:boolean}
interface Snapshot {program:Program; selected:number;pose?:Waypoint;draft?:boolean;time?:number;plan?:Plan|null}
function App({initial}:{initial:Initial}){
  const model=initial.model;
  const [p,P]=useState(initial.program);
  const [pt,Q]=useState(initial.pose||initial.program.points[initial.selected??0]);
  const [page,Page]=useState<Page>("pose");
  const [selected,Sel]=useState(initial.selected??0);
  const [mode,Mode]=useState<Mode>("select");
  const [tool,Tool]=useState<Tool>("gripper_center");
  const [hot,Hot]=useState(-1);
  const [pinned,Pin]=useState(-1);
  const [increment,Increment]=useState(1);
  const [theme,Theme]=useState(initialTheme);
  useLayoutEffect(()=>applyTheme(theme),[theme]);
  const [view,View]=useState<string>("iso");
  const priorView=useRef(view);
  const [flags,Flags]=useState<Flags>(initial.flags);
  const [plan,Plan]=useState<Plan|null>(initial.plan||null);
  const [t,T]=useState(initial.plan?.marks[initial.selected??0]||0);
  const [playing,Playing]=useState(false);
  const [rate,Rate]=useState(1);
  const [loop,Loop]=useState(false);
  const [planning,Planning]=useState(false);
  const [problem,Problem]=useState("");
  const [toast,Toast]=useState("");
  const [locked,Lock]=useState(false);
  const [draft,Draft]=useState(!!initial.pose);
  const [collision,Collision]=useState<string[]|null>(null);
  const [menu,Menu]=useState<""|"files"|"ros">("");
  const [dialog,Dialog]=useState<""|keyof typeof dialogs>("");
  const [phoneOpen,PhoneOpen]=useState(false);
  const [phoneFast,PhoneFast]=useState(false);
  const renderFlags=React.useMemo(()=>phoneFast?{...flags,fast:true}:flags,[flags,phoneFast]);
  const [ready,Ready]=useState(false);
  const [loaded,Loaded]=useState(0);
  const [fatal,Fatal]=useState("");
  const [info,InfoSet]=useState(initial.info);
  useEffect(()=>{
    if(info.phone_prompt&&Math.abs(Date.now()-info.phone_prompt)<30000)PhoneOpen(true);
  },[info.phone_prompt]);
  const [offline,Offline]=useState(false);
  const [active,Active]=useState(-1);
  const [full,Full]=useState(false);
  const observe=useObservation(model,page==="observe");
  const monitoring=observe.active||observe.historical||observe.pending;
  const onTrial=page==="trial";
  const trial=useTrial(onTrial,p,plan);
  const atTrial=useRef(false);atTrial.current=onTrial;
  const benchFlags=React.useMemo(()=>({...renderFlags,path:trial.showPath,probe:false,ghost:false}),[renderFlags,trial.showPath]);
  const measured=(page==="observe"||page==="pose")?observe.measured:undefined;
  const compare=(page==="pose"&&!observe.historical)||observe.overlay;
  const lens=page==="observe"&&observe.cast&&measured?observe.config?.wrist:undefined;
  const activeAxis=page==="pose"&&!playing&&mode==="select"?(hot>=0?hot:pinned):-1;
  const showVideos=page==="observe"&&observe.data.mode==="dual"&&monitoring;
  const [ikMessage,IkMessage]=useState("");
  const [canUndo,ChangeUndo]=useState(false);
  const [canRedo,ChangeRedo]=useState(false);
  const events=useRef<Events>(null);
  const stage=useRef<HTMLDivElement>(null);
  const viewport=useRef<Viewport|null>(null);
  const file=useRef<HTMLInputElement>(null);
  const planningId=useRef(0);
  const IK=useRef<{generation:number;pending:RequestTarget|null;running:boolean}>({generation:0,pending:null,running:false});
  const ikCurrent=useRef(pt); ikCurrent.current=pt;
  const tick=useRef(0);
  const seq=useRef(0);
  const skipAuto=useRef<Program|null>(null);
  const latest=useRef({p,pt,plan,playing,draft,t,selected,rate,loop,locked,tool,active});
  latest.current={p,pt,plan,playing,draft,t,selected,rate,loop,locked,tool,active};
  const history=useRef<{prev:Snapshot[];next:Snapshot[]}>({prev:[],next:[]});
  const editGroup=useRef({last:0,axis:-1,group:0});
  const gesture=useRef(0);
  const checkedPose=useRef<{point:Waypoint;boxes:BoxSpec[]}|null>(null);
  useEffect(()=>{
    const start=()=>{gesture.current++};
    window.addEventListener("pointerdown",start,true);
    return ()=>window.removeEventListener("pointerdown",start,true);
  },[]);
  const baseBox=useRef<Program|null>(null);
  const toastTimer=useRef(0);
  const toolPose=xyz(transforms(model,pt.q)[tool]);
  const ros=info.ros;
  const connecting=["boot","ssh","loading"].includes(ros.phase);
  const rosReady=["ready","planning"].includes(ros.phase);
  const shouldWait=connecting||ros.phase==="planning";

  function notify(message:string){
    Toast(message);clearTimeout(toastTimer.current);
    toastTimer.current=window.setTimeout(()=>Toast(""),3700)
  }
  function updateHistory(){
    ChangeUndo(history.current.prev.length>0);ChangeRedo(history.current.next.length>0)
  }
  function snapshot(before:Program):Snapshot{
    const s=latest.current;
    return {program:before,selected:s.selected,pose:s.pt,draft:s.draft,time:s.t,plan:s.plan}
  }
  function push(before:Program){
    const hist=history.current;
    hist.prev=[...hist.prev.slice(-29),snapshot(before)];hist.next=[];updateHistory();
    editGroup.current.last=0
  }
  function invalidateIK(){
    IK.current.generation++;IK.current.pending=null;
    IkMessage("")
  }
  function stop(){Playing(false);tick.current=0}
  function changePoint(a:Waypoint,cancel=true){
    const curr=latest.current;
    const key=cancel?a.q.findIndex((v,i)=>Math.abs(v-curr.pt.q[i])>1e-8):-2;
    if(cancel&&key<0&&Math.abs(a.gap-curr.pt.gap)<1e-8)return;
    const at=performance.now(),g=editGroup.current;
    if(!g.last||g.group!==gesture.current||g.axis!==key||at-g.last>540)push(curr.p);
    editGroup.current={last:at,axis:key,group:gesture.current};
    stop();if(cancel)invalidateIK();
    Q(a);ikCurrent.current=a;Draft(true)
  }
  function adjustJoint(idx:number,value:number){
    if(page!=="pose"||mode!=="select"||playing||idx<0||idx>5)return;
    const base=latest.current.pt;
    Pin(idx);
    changePoint({...base,q:base.q.map((v,k)=>k===idx?crop(value,...model.limits[k]):v)})
  }
  function changePage(v:Page){
    if(v==="trial"&&(observe.active||observe.pending)){
      notify("请先断开当前窗口的只读观测，再进入虚拟台架");return;
    }
    if(!onTrial&&v==="trial")priorView.current=view;
    if(onTrial&&v!=="trial")View(priorView.current);
    Page(v);Menu("");Active(-1);Hot(-1);Pin(-1);
    if(v==="observe"||v==="trial")stop();
    if(v!=="pose")Mode("select");
    invalidateIK();
  }
  function fromSample(){
    const sample=observe.data.sample;
    if(!sample||sample.source!=="ref_live"||sample.limit_axes.length||sample.enabled||sample.state||sample.fault)return;
    const start={name:"实测起点",q:[...sample.q],gap:25};
    transition({...p,points:[start,{...pt,name:"仿真目标"}]},0);
    changePage("teach");
    notify("已提取一次实测起点，仅用于仿真");
  }
  function changeMode(v:Mode){
    changePage("pose");Mode(v);Hot(-1);stop();
  }
  function transition(next:Program,index=0,opts:{save?:boolean; keepPose?:boolean;result?:Plan|null;noAuto?:boolean}={}){
    if(opts.save!==false)push(latest.current.p);
    editGroup.current.last=0;
    if(opts.noAuto)skipAuto.current=next;
    stop();invalidateIK();
    planningId.current++; Planning(false);
    const at=crop(index,0,next.points.length-1);
    P(next);Plan(opts.result||null);Problem("");
    Sel(at);T(opts.result?.marks[at]??0);
    if(!opts.keepPose){Q(next.points[at]);Draft(false)}
  }
  function undo(redo=false){
    const h=history.current, stack=redo?h.next:h.prev, other=redo?h.prev:h.next;
    const prior=stack.pop();
    if(!prior)return;
    other.push(snapshot(p));updateHistory();Active(-1);Toast("");
    transition(prior.program,prior.selected,{save:false,result:prior.plan,noAuto:!!prior.plan});
    if(prior.pose){Q(prior.pose);ikCurrent.current=prior.pose;Draft(!!prior.draft);T(prior.time??0);Sel(prior.selected)}
  }
  function choose(k:number){
    if(!p.points[k])return;
    editGroup.current.last=0;
    stop();invalidateIK();
    Sel(k);Q(p.points[k]);Draft(false);T(plan?.marks[k]||0);
  }
  function remember(overwrite=false){
    const base=latest.current;
    if(collision){notify("当前姿态有包络重叠，请调整后再记录");return}
    const list=base.p.points.slice();
    const idx=overwrite&&base.selected>=0?base.selected:list.length;
    if(idx>=48){notify("一个序列最多记录 48 个点位");return}
    list[idx]={...base.pt,name:list[idx]?.name||"点位 "+String(idx+1).padStart(2,"0")};
    transition({...base.p,points:list},idx);
    notify((overwrite?"已更新 ":"已记录 ")+"P"+String(idx+1).padStart(2,"0"));
  }

  function seek(v:number){
    if(!plan)return;
    stop();invalidateIK();Draft(false);T(v);Sel(plan.marks.findIndex(x=>Math.abs(x-v)<.0005));Q(atTime(plan,v));
  }
  function step(n:number){
    if(selected>=0){choose(crop(selected+n,0,p.points.length-1));return}
    if(!plan)return;
    const k=plan.marks.findIndex(m=>m>t+.001);
    choose(crop(n>0?(k<0?p.points.length-1:k):(k<0?p.points.length-2:k-1),0,p.points.length-1));
  }
  async function compute(program:Program,play=false){
    if(program.points.length<2)return;
    const id=++planningId.current;
    Planning(true);Problem("");stop();
    try{
      const res=await api<Plan&{superseded?:boolean}>("plan",{...program,window:windowId});
      if(id!==planningId.current||res.superseded)return;
      const idx=latest.current.selected;
      Plan(res);T(play?0:res.marks[Math.max(0,idx)]||0);
      if(play&&!latest.current.draft){Playing(true);Q(program.points[0]);Sel(-1)}
      if(program.engine==="moveit"){Flags(f=>({...f,path:true}));notify("MoveIt 2 已规划 "+res.rows.length+" 个轨迹点")}
    }catch(e){
      if(id===planningId.current){Plan(null);Problem(err(e))}
    }finally{if(id===planningId.current)Planning(false)}
  }
  function toggle(){
    if(playing){stop();return}
    if(draft){notify("请先记录或还原当前姿态");return}
    if(!plan){void compute(p,true);return}
    if(t>=plan.marks[plan.marks.length-1]-.001){T(0);Q(p.points[0])}
    invalidateIK();Sel(-1);Playing(true);tick.current=0;
  }
  useEffect(()=>{
    if(!playing||!plan)return;
    let id=0;
    const end=plan.marks[plan.marks.length-1];
    const play=(now:number)=>{
      const {rate,loop}=latest.current;
      if(!tick.current)tick.current=now-current/rate*1000;
      const dt=(now-tick.current)/1000*rate;
      if(dt>=end&&!loop){T(end);Q(atTime(plan,end));Sel(p.points.length-1);stop();return}
      current=dt%end;
      T(current);Q(atTime(plan,current));tick.current=now;
      id=requestAnimationFrame(advance);
    }
    let current=latest.current.t;
    const advance=(now:number)=>{
      const dt=Math.min(1,Math.max(0,(now-tick.current)/1000));
      tick.current=now;
      current+=dt*latest.current.rate;
      if(current>=end){
        if(!latest.current.loop){T(end);Q(atTime(plan,end));Sel(p.points.length-1);stop();return}
        current%=end;
      }
      T(current);Q(atTime(plan,current));
      id=requestAnimationFrame(advance);
    }
    id=requestAnimationFrame(play);
    return ()=>cancelAnimationFrame(id)
  },[playing,plan]);

  useEffect(()=>{
    if(skipAuto.current===p){skipAuto.current=null;return}
    if(p.engine!=="local"||p.points.length<2)return;
    const h=setTimeout(()=>void compute(p),240);
    return ()=>clearTimeout(h);
  },[p]);
  useEffect(()=>{
    if(playing)return;
    let valid=true;
    const h=setTimeout(()=>api<{collision:string[]|null}>("check",{...pt,boxes:p.boxes}).then(r=>{
      if(valid){checkedPose.current={point:pt,boxes:p.boxes};Collision(r.collision)}
    }).catch(()=>{if(valid)Collision(null)}),55);
    return ()=>{valid=false;clearTimeout(h)}
  },[p.boxes,pt,playing]);
  useEffect(()=>{
    if(playing)return;
    const h=setTimeout(()=>{
      try{
        localStorage.setItem(KEY,JSON.stringify({...projectData(p,plan),selected:Math.max(0,selected),pose:draft?pt:undefined}));
        localStorage.setItem(FLAGS,JSON.stringify(flags))
      }catch{}
    },300);
    return ()=>clearTimeout(h)
  },[p,selected,draft,pt,playing,flags,plan]);

  function target(position:number[],orientation:number[]|null,end=true){
    if(playing)return;
    IK.current.pending={xyz:position,rpy:orientation,end};
    void solvePending()
  }
  async function solvePending(){
    const job=IK.current;
    if(job.running)return;
    job.running=true;
    while(job.pending){
      const dest=job.pending,generation=job.generation;
      job.pending=null;
      const seed=ikCurrent.current;
      const source=latest.current;
      const rpy=dest.rpy??(source.locked?xyz(transforms(model,seed.q)[source.tool]).rpy:null);
      try{
        const value=await api<{q:number[]}>("ik",{q:seed.q,tool:source.tool,xyz:dest.xyz,rpy,quick:!dest.end});
        if(generation!==job.generation)continue;
        if(Math.max(...value.q.map((v,i)=>Math.abs(v-seed.q[i])))>50&&!dest.end)throw Error("接近奇异位形，请减小拖动距离");
        changePoint({...seed,q:value.q},false);IkMessage("");
      }catch(e){
        if(generation===job.generation){
          IkMessage(err(e));
          if(dest.end)viewport.current?.resetHandle();
        }
      }
    }
    job.running=false;
  }
  function setBoxes(b:BoxSpec[],which:number){
    transition({...p,boxes:b},Math.max(0,selected),{keepPose:true});
    Active(which)
  }
  events.current={
    drag:(...args)=>{if(!onTrial)target(...args)},
    select:i=>{if(onTrial){if(i>=0&&i<6)trial.setAxis(i);return}if(i>=0){changeMode("select");Pin(i)}else{Hot(-1);Pin(-1);Active(-1)}},
    camera:()=>View("custom"),
    box:(i,c,done)=>{
      if(onTrial)return;
      if(active!==i){changePage("scene");Active(i);stop();return}
      const next=p.boxes.map((b,k)=>k===i?{...b,center:c.map((v,j)=>round(crop(v,j===2?b.size[2]/2:-1800,1800),1))}:b);
      if(!baseBox.current)baseBox.current=p;
      if(done){push(baseBox.current);baseBox.current=null}
      transition({...p,boxes:next},Math.max(0,selected),{save:false,keepPose:true,noAuto:!done})
    }
  };
  function frame(v:ViewName,fit=false){
    View(v);
    viewport.current?.frame(v,!onTrial&&!fit&&v==="iso"&&pt.q.every((q,i)=>q===workPose[i])&&p.boxes.length===0,true);
  }
  useEffect(()=>{
    let disposed=false;
    const controller=new AbortController();
    const read=async()=>{
      const res=await fetch("/arm.bin",{signal:controller.signal});
      if(!res.ok)throw Error("无法打开模型资源");
      if(!res.body)return res.arrayBuffer();
      const reader=res.body.getReader(),buffer=new Uint8Array(model.bytes);
      let offset=0,prev=0;
      while(true){
        const block=await reader.read();
        if(block.done)break;
        if(block.value.length>buffer.byteLength-offset)throw Error("模型索引与几何资源不一致");
        buffer.set(block.value,offset);
        offset+=block.value.length;
        const next=Math.floor(offset*100/buffer.byteLength);
        if(next>=prev+5||next===100){Loaded(next);prev=next}
      }
      if(offset!==buffer.byteLength)throw Error("模型加载未完成，请重新打开");
      return buffer.buffer
    };
    read().then(bytes=>{
      if(disposed||!stage.current)return;
      const proxy:Events={drag:(...a)=>events.current!.drag(...a),select:i=>events.current!.select(i),
        camera:()=>events.current!.camera(),box:(...a)=>events.current!.box(...a)};
      const vp=new Viewport(stage.current,model,bytes,proxy,()=>{
        Ready(true);document.body.dataset.ready="yes";
      });
      viewport.current=vp;
      const current=latest.current;
      vp.set({pose:current.pt,start:current.p.points[0],plan:current.plan,flags,tool,mode,boxes:current.p.boxes,activeBox:active,playing:current.playing,hot:activeAxis,collision:false,theme});
    }).catch(e=>{if(!disposed){console.error(e);Fatal(err(e))}});
    return ()=>{disposed=true;controller.abort();viewport.current?.dispose()}
  },[]);
  useLayoutEffect(()=>{
    if(onTrial){
      viewport.current?.set({...trial.stage,activeBox:-1,flags:benchFlags,theme,mode:"select",tool:"gripper_center",bench:true});
      return;
    }
    viewport.current?.set({pose:pt,start:p.points[0],plan:observe.historical?null:plan,flags:renderFlags,tool,mode,boxes:p.boxes,activeBox:page==="scene"?active:-1,playing,hot:activeAxis,collision:!!collision,measured,compare,lens,theme});
  },[pt,p,tool,mode,plan,renderFlags,active,page,activeAxis,playing,collision,ready,measured,compare,lens,observe.historical,theme,trial.stage,benchFlags]);
  const benchScene=trial.kind==="twin"?trial.state?.origin.join(","):trial.kind==="report"?trial.report?.id:trial.rows.length?"loaded":"";
  useEffect(()=>{
    // 装载不同起点时重新取景。同一实验切换对照组时保留手动视角。
    if(onTrial&&ready&&trial.kind!=="plane"&&benchScene)frame("iso",true);
  },[onTrial,ready,trial.kind,benchScene]);
  useEffect(()=>{
    let active=true,id=0;
    const poll=async()=>{
      try{
        const status=await api<StudioInfo>("info");
        if(!active)return;
        if(status.session!==initial.info.session){location.reload();return}
        InfoSet(status);Offline(false);
        if(!atTrial.current&&status.revision>seq.current){
          const event=await api<Preview>("events");
          if(active&&!atTrial.current&&event.revision>seq.current){
            seq.current=event.revision;
            changePage("pose");Menu("");Dialog("");
            transition(event.task,0,{result:event.plan,noAuto:true});
            if(event.plan&&event.play)Playing(true);
            notify("已载入 Python 发送的 "+event.task.points.length+" 个点位")
          }
        }
      }catch(e){if(active)Offline(true)}
      if(active)id=window.setTimeout(poll,850);
    };
    void poll();
    return ()=>{active=false;clearTimeout(id)}
  },[]);
  async function background(start:boolean,attach=false){
    if(!start){
      planningId.current++;Planning(false);Problem("");
    }
    Menu("");
    try{
      const status=await api<RosInfo>(start?(attach?"ros/attach":"ros/start"):"ros/stop",start?{}:{release:true});
      InfoSet(prev=>({...prev,ros:status}));
      notify(start?"ROS 2 规划已就绪":status.note||"已断开规划服务")
    }catch(e){notify(err(e))}
  }

  async function importFile(e:React.ChangeEvent<HTMLInputElement>){
    const item=e.target.files?.[0];e.target.value="";
    if(!item)return;
    try{
      if(item.size>240000)throw Error("工程过大，请选择 Studio 导出的 JSON 文件");
      const source=JSON.parse(await item.text());
      if(source.recording){
        const loaded=await api<Recording>("recording",{request:source.program,result:source.recording});
        transition(loaded.task,0,{result:loaded.plan,noAuto:true});
        Flags(f=>({...f,path:true}))
      }else{
        const validated=await api<Program>("validate",source.program??source);
        transition(validated);
      }
      changePage("pose");
      notify("已导入 "+item.name);
    }catch(e){notify("无法导入 · "+err(e))}
  }
  async function detour(){
    Menu("");stop();
    try{
      const data=await api<Recording>("demo/detour",{});
      changePage("pose");Tool("gripper_center");
      transition(data.task,0,{result:data.plan,noAuto:true});
      Flags(f=>({...f,path:true,ghost:false}));
      notify("正在回放已保存的 MoveIt 绕障轨迹");
      Playing(true);
    }catch(e){notify(err(e))}
  }
  function exportProject(){
    Menu("");
    const data=projectData(p,plan);
    if(plan?.source==="moveit"&&!data.recording)notify("轨迹记录较大，工程仅保存点位和场景");
    download("Dummy-V2B.json",JSON.stringify(data),"application/json")
  }
  // 配对手机只调用当前窗口已有的编辑函数。所有规划、历史和撤销栈均由电脑持有。
  const phoneBlocked=offline?"电脑服务已断开":dialog?"请先关闭电脑上的对话框":
    onTrial&&trial.reviewOpen?"请在电脑完成复核后再回放":"";
  function mobileEdit({action,i=-1,value,end}:MobileCommand):string|void{
    if(phoneBlocked)return phoneBlocked;
    const n=Number(value);
    if(onTrial){
      if(action==="trialPath"){trial.pathSet(value===true);return}
      if(trial.running||trial.pending||!trial.duration)return "当前试验仅在电脑上操作";
      if(action==="trialPlay"){if(trial.playing!==value)trial.toggle();return}
      if(action==="trialSeek"){trial.seek(trial.duration*n);return}
      return "请在电脑退出试验台后再调姿";
    }
    const ensurePose=()=>{
      if(page!=="pose"||mode!=="select"){changeMode("select");Full(false)}
    };
    if(action==="page"){
      Full(false);
      if(value==="pose"||value==="tcp")changeMode(value==="pose"?"select":"translate");
      else changePage(value==="teach"?"teach":"observe");
      return;
    }
    if(action==="history"){
      if(observe.pending||observe.active||!observe.config)return "请先在电脑断开实时观测";
      changePage("observe");Full(false);observe.enterHistory();return;
    }
    if(action==="historyPlay"||action==="historySeek"||action==="historyClose"){
      if(!observe.historical)return "请先打开历史记录";
      if(action==="historyPlay"){if(observe.running!==value)observe.historyToggle()}
      else {observe.Run(false);observe.Record(action==="historyClose"?-1:crop(i,0,observe.config!.history.rows.length-1))}
      return;
    }
    if(action==="sync"){observe.Sync(value===true);return}
    if(action==="overlay"){observe.Overlay(value===true);return}
    if(page==="observe")return "观测页只读，请先切到调姿或示教";
    if(action==="play"){
      if(value===playing)return;
      if(!value){stop();return}
      if(planning||!plan||draft)return draft?"请先记录或还原姿态":"等待电脑生成可播放轨迹";
      toggle();return;
    }
    if(action==="seek"){if(plan)seek(n*plan.marks[plan.marks.length-1]);return}
    if(action==="rate"){Rate(n);return}
    if(action==="loop"){Loop(value===true);return}
    if(action==="path"){Flags(current=>({...current,path:value===true}));return}
    if(action==="pick"){choose(i);return}
    if(action==="previous"||action==="next"){step(action==="next"?1:-1);return}
    if(playing)return "请先暂停预演";
    if(action==="step"){Increment(n);return}
    if(action==="lock"){invalidateIK();Lock(value===true);return}
    if(action==="tool"){invalidateIK();Tool(value==="tcp"?"tcp":"gripper_center");return}
    if(action==="select"){ensurePose();Hot(-1);Pin(i<6?i:-1);return}
    if(action==="axis"){
      if(i!==6)ensurePose();
      Hot(-1);Pin(i<6?i:-1);
      changePoint(i===6?{...pt,gap:n}:{...pt,q:pt.q.map((v,k)=>i===k?n:v)});
      return;
    }
    if(action==="tcp"){
      const dest=[...toolPose.xyz,...toolPose.rpy];dest[i]=n;
      Mode(i<3?"translate":"rotate");
      target(dest.slice(0,3),i<3&&!locked?null:dest.slice(3),!!end);return;
    }
    if(action==="preset"){
      ensurePose();Pin(-1);
      const q=value==="work"?workPose:model.presets[String(value)];
      changePoint({...pt,q:[...q],gap:25});return;
    }
    if(action==="restore"){choose(Math.max(0,selected));return}
    if(action==="undo"||action==="redo"){undo(action==="redo");return}
    if(action==="speed"||action==="rename"){
      if(selected<0||draft)return "请先记录或还原姿态";
      if(action==="speed"){
        if(p.speed!==n)transition({...p,speed:n},selected);
      }else{
        const points=p.points.map((a,i)=>i===selected?{...a,name:String(value)}:a);
        transition({...p,points},selected,{result:plan,noAuto:!!plan});
      }
      return;
    }
    if(action==="record"||action==="update"){
      if(IK.current.running)return "请等待末端求解完成";
      const check=checkedPose.current;
      if(!check||check.point!==pt||check.boxes!==p.boxes)return "正在检查碰撞，请稍后再记录";
      if(collision)return "当前姿态存在包络重叠";
      if(action==="record"&&p.points.length>=48)return "一个序列最多 48 个点位";
      if(action==="update"&&selected<0)return "请先选择点位";
      remember(action==="update");return;
    }
    if(["up","down","remove"].includes(action)){
      if(draft||selected<0||p.points.length<2)return "请先选择已保存的点位";
      const pts=p.points.slice(),[point]=pts.splice(selected,1);
      const at=action==="remove"?Math.max(0,selected-1):crop(selected+(action==="up"?-1:1),0,pts.length);
      if(action!=="remove")pts.splice(at,0,point);
      transition({...p,points:pts},at);return;
    }
    return "操作不可用"
  }
  useEffect(()=>{
    const press=(e:KeyboardEvent)=>{
      const target=e.target as HTMLElement;
      if(onTrial&&trial.reviewOpen){if(e.key==="Escape")trial.openReview(false);return}
      if(phoneOpen){if(e.key==="Escape")PhoneOpen(false);return}
      if(onTrial&&trial.running&&e.key==="Escape"){e.preventDefault();void trial.command("stop");Full(false);return}
      if(e.key==="Escape"){Dialog("");Menu("");Full(false);Mode("select");Active(-1);Hot(-1);Pin(-1);return}
      if(dialog||menu||target.matches("input,select,textarea,[contenteditable=true]"))return;
      if(onTrial){
        if(e.ctrlKey||e.metaKey||e.repeat)return;
        if(e.code==="Space"){e.preventDefault();trial.toggle()}
        if(e.code==="ArrowRight"||e.code==="ArrowLeft"){e.preventDefault();trial.seek(trial.rows[crop(trial.index+(e.code==="ArrowRight"?1:-1),0,trial.rows.length-1)]?.[0]||0)}
        if(e.code==="KeyF")frame("iso",true);
        if(e.code==="KeyW")frame("wrist");
        if(e.code==="KeyB")frame("base");
        if(e.code==="KeyG")Flags({...flags,grid:!flags.grid});
        if(e.code==="KeyT")trial.pathSet(!trial.showPath);
        if(e.altKey&&/^Digit[1-6]$/.test(e.code))trial.setAxis(Number(e.code.slice(-1))-1);
        return;
      }
      if(e.ctrlKey||e.metaKey){
        if(e.key==="z"||e.key==="y"){e.preventDefault();undo(e.key==="y"||e.shiftKey)}
        return;
      }
      if(page==="pose"&&mode==="select"&&!playing&&pinned>=0&&["ArrowUp","ArrowDown"].includes(e.code)){
        e.preventDefault();
        adjustJoint(pinned,round(pt.q[pinned]+(e.code==="ArrowUp"?1:-1)*(e.shiftKey?.1:increment),1));
        return;
      }
      if(page==="pose"&&e.altKey&&/^Digit[1-6]$/.test(e.code)){
        e.preventDefault();changeMode("select");Pin(Number(e.code.slice(-1))-1);return
      }
      if(e.repeat&&e.code!=="ArrowRight"&&e.code!=="ArrowLeft")return;
      if(observe.historical&&e.code==="Space"){e.preventDefault();observe.historyToggle();return}
      if(page==="observe"&&["KeyR","ArrowLeft","ArrowRight"].includes(e.code))return;
      switch(e.code){
        case "Space":e.preventDefault();if(!planning)toggle();break;
        case "KeyR":if(!playing)remember();break;
        case "KeyF":frame("iso",true);break;
        case "KeyW":frame("wrist");break;
        case "KeyB":frame("base");break;
        case "KeyT":Flags({...flags,path:!flags.path});break;
        case "KeyG":Flags({...flags,grid:!flags.grid});break;
        case "Digit1":changeMode("select");break;
        case "Digit2":changeMode("translate");break;
        case "Digit3":changeMode("rotate");break;
        case "ArrowLeft":step(-1);break;
        case "ArrowRight":step(1);break;
      }
    };
    window.addEventListener("keydown",press);
    return ()=>window.removeEventListener("keydown",press);
  });

  return <main className={"studio"+(full?" fullscreen":"")+(onTrial?" trial-page":"")+(onTrial&&trial.kind==="plane"?" plane-page":"")}>
    {menu&&<button className="outside header-outside" aria-label="关闭菜单" onClick={()=>Menu("")}/>}
    <header>
      <div className="row brand-group">
        <div className="brand"><img src="/logo.svg" alt=""/><strong>Dummy Studio <i>X</i></strong></div>
        <span className="title-divider"/>
        <div className="relative">
          <button className="project" disabled={onTrial} title={onTrial?"退出试验台后可切换工程":"工程与示例"} aria-label="Dummy V2B" aria-expanded={menu==="files"} onClick={()=>Menu(menu==="files"?"":"files")}><Box/><span>Dummy V2B</span><ChevronDown/></button>
          {menu==="files"&&<div className="menu files">
            <button onClick={()=>{Menu("");Dialog("fresh")}}><FilePlus2/>从当前姿态新建</button>
            <button onClick={()=>{Menu("");file.current?.click()}}><FolderOpen/>打开工程</button>
            <button onClick={exportProject}><Download/>导出工程</button>
            <hr/><button onClick={()=>{Menu("");Dialog("demo")}}><RefreshCw/>四点示教示例</button>
            <button onClick={()=>void detour()}><Route/>离线回放绕障</button>
          </div>}
          <input type="file" accept=".json,application/json" hidden ref={file} onChange={importFile}/>
        </div>
      </div>
      <nav>{tabs.map(([v,label,Icon])=><button key={v} aria-current={page===v?"page":undefined} onClick={()=>changePage(v)}><Icon/>{label}</button>)}</nav>
      <div className="row header-actions">
        {monitoring?<button className={"obs-status "+observe.data.phase} title="返回实机观测" onClick={()=>changePage("observe")}><i/>{phaseLabel[observe.data.phase]}</button>:
          info.observer?<button className="obs-status watch" title="其他窗口或脚本正在读取设备，点击查看观测入口" onClick={()=>changePage("observe")}><i/>{info.observer.phase==="dual"?"双路采集中":"外部只读"}</button>:
          <span className={"status"+(offline?" lost":"")}><span className="dot"/>{offline?"服务断开":"离线仿真"}</span>}
        <div className="relative">
          <button className={"ros-switch"+(rosReady?" live":"")} onClick={()=>Menu(menu==="ros"?"":"ros")} aria-expanded={menu==="ros"}>
            {shouldWait?<LoaderCircle className="spin"/>:<Network className="network"/>}ROS 2<ChevronDown/>
          </button>
          {menu==="ros"&&<RosPanel ros={ros} start={()=>void background(true)} attach={()=>void background(true,true)} stop={()=>void background(false)}/>}
        </div>
        <PhoneDock data={{page,mode,p,pt,plan:onTrial?trial.stage.plan:plan,pinned,increment,tool,locked,selected,draft,collision,planning,playing,time:t,
          loop,rate,canUndo,canRedo,observe,trial:onTrial?trial:undefined,path:onTrial?trial.showPath:flags.path,
          notice:onTrial?trial.error:ikMessage||problem,blocked:phoneBlocked}}
          edit={mobileEdit} show={phoneOpen} setShow={PhoneOpen} simplify={PhoneFast}/>
        <div className="header-extra">
          <ToolButton label={theme==="night"?"切换亮色":"切换深色"} onClick={()=>Theme(theme==="night"?"day":"night")}>{theme==="night"?<Sun/>:<Moon/>}</ToolButton>
          <ToolButton label="操作指南" onClick={()=>Dialog("help")}><CircleHelp/></ToolButton>
        </div>
      </div>
    </header>
    <div className={"workspace"+(showVideos&&!full?" dual-layout":"")}>
      <div className="surface">
        <div className="viewport" ref={stage}/>
        {ready&&onTrial&&<TrialHud t={trial} full={full} zoom={view==="grasp"} toggleZoom={()=>frame(view==="grasp"?"iso":"grasp",true)}/>}
        {ready&&!onTrial&&<ToolReadout tool={tool} height={toolPose.xyz[2]} active={flags.probe&&mode==="select"&&activeAxis<0&&!monitoring&&active<0&&page!=="observe"&&!playing}
          change={()=>changeMode("translate")}/>}
        {ready&&activeAxis>=0&&<JointDial key={activeAxis} i={activeAxis} value={pt.q[activeAxis]} range={model.limits[activeAxis]}
              change={n=>adjustJoint(activeAxis,n)} pin={()=>Pin(activeAxis)}
              restore={()=>adjustJoint(activeAxis,model.presets.home[activeAxis])} done={()=>{Hot(-1);Pin(-1)}}/>}
        {flags.grid&&<div className="stage-scale" title="视图中心平面比例尺"/>}
        {(monitoring||page==="observe")&&<div className="view-legend">
          {measured?<><span><i/>{observe.historical?"历史记录":observe.data.phase==="sleep"?"主控休眠快照":showVideos&&observe.synchronized&&observe.data.pair?.q?"图对插值":"六轴实测"}</span>
            {compare&&<span><i className="blue"/>仿真目标</span>}{lens&&<span><i className="green"/>参考视锥</span>}</>:
            <span><i/>当前仅显示仿真</span>}
          {observe.active&&page!=="observe"&&<button onClick={()=>void observe.disconnect()}>断开观察</button>}
        </div>}
        <StageTools mode={mode} change={changeMode} frame={frame} view={view} flags={onTrial?benchFlags:flags} setFlags={v=>{
          if(onTrial){trial.pathSet(v.path);Flags({...flags,grid:v.grid,axes:v.axes,shadow:v.shadow,fast:v.fast,shell:v.shell,dial:v.dial,camera:v.camera})}
          else Flags(v);
        }} full={full} maximize={()=>Full(!full)} box={active>=0} inspect={onTrial}/>
        <div className="history">
          <ToolButton label="撤销序列变更 · Ctrl+Z" disabled={!canUndo} onClick={()=>undo()}><Undo2/></ToolButton>
          <ToolButton label="重做 · Ctrl+Y" disabled={!canRedo} onClick={()=>undo(true)}><Redo2/></ToolButton>
        </div>
        <div className="hints">
          {activeAxis>=0?<><span>J{activeAxis+1} · {axisTitles[activeAxis]}</span><span>拖动圆环</span><span>按住 Shift 精调</span></>:mode==="select"&&active<0?<><span><Mouse/>左键旋转</span><span>右键平移</span><span>滚轮缩放</span></>:
            <span><Move/>{active>=0?"拖动坐标轴移动障碍物":mode==="rotate"?"拖动圆环旋转"+uiNames[tool]:"拖动坐标轴移动"+uiNames[tool]}</span>}
        </div>
        <div className="stage-note">
          {offline?<span className="err"><WifiOff/>服务断开，请重新启动 Studio</span>:toast?<span>{toast}</span>:connecting?
            <span><LoaderCircle className="spin"/>{ros.phase==="ssh"&&ros.note?ros.note.split("。")[0]:phases[ros.phase]} · 可继续编辑</span>:collision&&!onTrial?
              <span className="err"><AlertTriangle/>{collision.join(" · ")}包络重叠</span>:null}
        </div>
        {!ready&&<div className="stage-loading">{fatal?<><AlertTriangle/><b>三维视图加载失败</b><span>{fatal}</span><button onClick={()=>location.reload()}>重新加载</button></>:
          <div className="boot-track" role="status"><img src="/logo.svg" alt=""/><b>Dummy V2B</b>
            <div className="row title-row"><span>{loaded===100?"正在初始化渲染":"正在加载模型"}</span><em>{loaded}%</em></div><div className="boot-progress"><i style={{width:loaded+"%"}}/></div>
          </div>}</div>}
      </div>
      {!full&&<aside className="inspector">
        {onTrial&&<TrialPanel t={trial}/>}
        {page==="observe"&&<ObservePanel o={observe} model={model} available={info.observe_available} point={pt} tool={tool} setTool={Tool}
          fromSample={fromSample} onView={stop}/>}
        {page==="pose"&&<PoseControl model={model} point={pt} change={changePoint} pose={toolPose} tool={tool} setTool={v=>{invalidateIK();Tool(v)}} mode={mode} setMode={changeMode} solve={target}
          hot={hot} setHot={Hot} pin={Pin} pinned={pinned} increment={increment} setIncrement={Increment} lock={locked} setLock={Lock} busy={playing} collision={collision} draft={draft} updatePoint={()=>remember(true)}
          record={()=>remember()} restore={()=>choose(Math.max(selected,0))} selected={selected} notice={ikMessage}/>}
        {page==="teach"&&<Teach p={p} plan={plan} selected={selected} pick={choose} set={(v,i)=>transition(v,i??Math.max(0,selected),{keepPose:i===undefined&&draft})}
          record={()=>remember()} planning={planning} replan={()=>void compute(p)} dirty={draft} overwrite={()=>remember(true)}/>}
        {page==="scene"&&<ScenePanel boxes={p.boxes} active={active} select={Active} setBoxes={setBoxes}/>}
        {page==="python"&&<PythonPanel p={p} toast={notify}/>}
      </aside>}
      {!full&&showVideos&&<CameraDock o={observe}/>}
      {!full&&observe.historical&&<HistoryBar o={observe}/>}
      {!full&&onTrial&&<TrialChart t={trial}/>}
      {!full&&!onTrial&&!showVideos&&!observe.historical&&<Timeline p={p} plan={plan} t={t} playing={playing} loop={loop} rate={rate} setRate={Rate} toggle={toggle} repeat={()=>Loop(!loop)} step={step}
        seek={seek} pick={choose} selected={selected} planning={planning} replan={()=>void compute(p)}
        changeEngine={engine=>transition({...p,engine},Math.max(0,selected),{keepPose:true})} error={problem} dirty={draft} edit={()=>changePage("teach")}/>}
    </div>
    {onTrial&&trial.reviewOpen&&<GateReview t={trial}/>}
    {dialog&&<div className="overlay" onMouseDown={e=>{if(e.target===e.currentTarget)Dialog("")}}>
      <section className="dialog" role="dialog" aria-modal="true" aria-label={dialogs[dialog]}>
        <div className="row title-row"><h2>{dialogs[dialog]}</h2><ToolButton label="关闭" onClick={()=>Dialog("")}><X/></ToolButton></div>
        {dialog==="help"?<>
          <p>点击模型或 J1–J6 轴号，拖动圆环调角度。按住 Shift 可精调，双击轴号单独恢复该轴原点。记录两个以上点位后即可预演。</p>
          <p>在「示教」中拖动点位排序。时间轴可切换最大轴速和六轴曲线，悬停查看采样值。左上角 Dummy V2B 菜单可打开工程和离线绕障回放。</p>
          <div className="keys">{[["选择、平移、旋转","1 / 2 / 3"],["选中关节","Alt + 1–6"],["微调选中轴","↑ / ↓"],["精调 0.1°","Shift + ↑ / ↓"],["记录点位","R"],["播放或暂停","空格"],["上一个或下一个点位","← / →"],["腕部与底座特写","W / B"],["适应窗口","F"],["网格、轨迹","G / T"],["取消选中或退出专注视图","Esc"],["撤销与重做","Ctrl + Z / Y"]].map(([n,k])=><div key={n}><span>{n}</span><kbd>{k}</kbd></div>)}</div>
          <p>位置以基座为原点，单位为毫米。姿态为固定轴 XYZ 欧拉角，单位为度。工具点可在夹爪中心与法兰中心之间切换，两者相距 125 mm。</p>
          <p>“观测”可读取失能状态下的主控和双 USB 相机。休眠时可读主控快照。结束时点击“断开”，等待释放完成。三维回放和仿真预演均不会向电机发指令。</p>
          <p>在「试验台」预检示教轨迹，选择「六轴往返」可以体验虚拟控制。Esc 停止仿真，空格只播放记录。实验室提供抓取对照、顶视复核和策略比较。</p>
          <p>碰撞判断基于模型与离散采样。物理实验采用简化夹指与假定摩擦参数，无法代表现场负载或软线缆。</p>
          <footer>Dummy Studio X {info.version} <a href="/licenses.txt" target="_blank" rel="noreferrer">开源许可</a></footer>
        </>:<>
          <p>{dialog==="fresh"?"仅保留当前姿态作为起点，清空场景障碍物。":"载入内置的四点示教序列并恢复示例视图。"}原序列可以用撤销恢复。</p>
          <div className="row"><button className="secondary" onClick={()=>Dialog("")}>取消</button>
            <button className="primary" onClick={()=>{
              transition(dialog==="fresh"?{points:[{...pt,name:"起始位"}],boxes:[],engine:"local",speed:15}:demo());
              changePage("pose");Dialog("");
              if(dialog==="demo"){Flags(defaultFlags);Tool("gripper_center");View("iso");setTimeout(()=>viewport.current?.frame("iso",true),60)}
            }}>{dialogs[dialog]}</button></div>
        </>}
      </section>
    </div>}
  </main>
}

async function init(){
  const root=createRoot(document.getElementById("root")!);
  try{
    const [model,info]=await Promise.all([getModel(),api<StudioInfo>("info")]);
    const initial:Initial={model,info,program:demo(),flags:{...defaultFlags}};
    try{
      const prev=JSON.parse(localStorage.getItem(KEY)||"null");
      const flags=JSON.parse(localStorage.getItem(FLAGS)||"{}");
      for(const key of Object.keys(defaultFlags) as (keyof Flags)[])if(typeof flags[key]==="boolean")initial.flags[key]=flags[key];
      if(prev?.program){
        initial.program=await api<Program>("validate",prev.program);
        if(prev.recording)initial.plan=(await api<Recording>("recording",{request:initial.program,result:prev.recording})).plan;
        if(Number.isInteger(prev.selected)&&initial.program.points[prev.selected])initial.selected=prev.selected;
        if(prev.pose)initial.pose=(await api<Program>("validate",{points:[prev.pose]})).points[0]
      }
    }catch{}
    root.render(<App initial={initial}/>)
  }catch(e){root.render(<div className="startup">{err(e)}<button onClick={()=>location.reload()}>重试</button></div>)}
}
void init()
