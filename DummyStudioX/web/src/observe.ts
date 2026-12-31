import {useEffect,useMemo,useRef,useState} from 'react';
import {api,Model,transforms,xyz,Waypoint,XYZ,Tool} from './model';

export type Lens={width:number;height:number;matrix:number[][];rotate:boolean;reference_only:true};
export type ObserveConfig={
  wrist:Lens;
  top:{board:number[];pixel_to_board:number[][];board_to_pixel:number[][];version:string;reference_only:true};
  history:{name:string;source:string;rows:number[][]};
};
export type Side="top"|"wrist";
type Board={low:boolean;port:string;closed:boolean;cpu_mhz:number;kpu_mhz:number;temp_c:number|null;at:string};
type Frame={seq:number;fps:number;sent_ns:number;received_ns:number};
export type CamPair={id:number;age_ms:number;skew_ms:number;top:Frame;wrist:Frame;q:number[]|null};
export type Measure={
  q:number[];pose:Record<Tool,XYZ>;start_axes:number[];limit_axes:number[];rest_delta:number[];
  arrived:boolean[];enabled:boolean;state:number;fault:number;power:number;flags:number;
  age_ms:number;rtt_ms:number|null;host_age_ms:number;hz:number;dropped:number;number:number;
  source:"ref_live"|"ref_sleep"|"record";at:string;temperature_c:number|null;temperature_at:string|null;
};
export type Payload={phase:string;mode:"ref"|"dual";message:string;sample:Measure|null;pair:CamPair|null;
  boards:Partial<Record<Side,Board>>;received:number;pairs:number;rejected:number;images?:Record<Side,string>;
  execution_allowed:false;
};
const zero:Payload={phase:"off",mode:"ref",message:"",sample:null,pair:null,boards:{},received:0,pairs:0,rejected:0,execution_allowed:false};
const reasons=(e:unknown)=>e instanceof Error?e.message:"读取设备失败";
export const phaseLabel:Record<string,string>={off:"未连接",checking:"检查主控",identity:"核验双板身份",starting:"启动双相机",watch:"主控只读",dual:"双路只读",sleep:"休眠快照",stale:"反馈过期",closing:"释放设备",error:"观察中断",record:"历史回放"};
const windows=[[-.1,.1],[-78.2,-74.95],[179.95,183.1],[-.15,.15],[-.15,.15],[-.5,.5]];
function historyFrame(row:number[],index:number,model:Model):Measure {
  const q=row.slice(1,7),m=transforms(model,q),flags=row[7];
  return {q,flags,source:"record",power:0,state:row[8],fault:row[9],enabled:!!(flags&1),age_ms:row[10],number:index+1,
    rtt_ms:null,host_age_ms:0,hz:0,dropped:0,temperature_c:null,temperature_at:null,at:"",
    pose:{tcp:xyz(m.tcp),gripper_center:xyz(m.gripper_center)},arrived:q.map((_,i)=>!!(flags&(1<<(9+i)))),
    limit_axes:q.flatMap((v,i)=>v<model.limits[i][0]||v>model.limits[i][1]?[i+1]:[]),
    start_axes:q.flatMap((v,i)=>v<windows[i][0]||v>windows[i][1]?[i+1]:[]),
    rest_delta:q.map((x,i)=>x-model.presets.resting[i])}
}

export function useObservation(model:Model,visible:boolean){
  const [config,Config]=useState<ObserveConfig|null>(null);
  const [payload,Payload]=useState<Payload>(zero);
  const [overlay,Overlay]=useState(true);
  const [cast,Cast]=useState(false);
  const [showGrid,Grid]=useState(false);
  const [synchronized,Sync]=useState(false);
  const align=useRef(false);align.current=synchronized;
  const [zoom,Zoom]=useState<Side|null>(null);
  const [record,Record]=useState(-1);
  const [running,Run]=useState(false);
  const [active,Active]=useState(false);
  const [pending,Pending]=useState(false);
  const [stopNote,StopNote]=useState("");
  const token=useRef(""),generation=useRef(0),timer=useRef(0),stale=useRef(0),lostVideo=useRef(0);
  const requested=useRef(visible);requested.current=visible;
  const frameId=useRef(-1);
  const lastPics=useRef<Record<Side,string>|undefined>(undefined);
  const inControl=useRef(false);

  useEffect(()=>{api<ObserveConfig>("observation").then(Config).catch(()=>{})},[]);
  useEffect(()=>{
    if(!visible){
      Run(false);Record(-1);Zoom(null);
      lastPics.current=undefined;frameId.current=-1;
      Payload(p=>p.images?{...p,images:undefined}:p);
    }
  },[visible]);
  useEffect(()=>{
    if(!running||record<0||!config)return;
    const rows=config.history.rows;
    const begin=performance.now()-rows[record][0];
    let j=record,id=0;
    const step=(t:number)=>{
      const ms=t-begin;
      while(j+1<rows.length&&rows[j+1][0]<=ms)j++;
      Record(j);
      if(j+1<rows.length)id=requestAnimationFrame(step);else Run(false)
    };
    id=requestAnimationFrame(step);
    return ()=>cancelAnimationFrame(id);
  },[running,config]);

  function resetFrames(){
    clearTimeout(timer.current);clearTimeout(stale.current);clearTimeout(lostVideo.current);
    frameId.current=-1;lastPics.current=undefined;Zoom(null);
  }
  function releasePage(){
    ++generation.current;
    resetFrames();
    const ticket=token.current;token.current="";
    if(ticket)void fetch("/api/observe/stop",{method:"POST",headers:{"Content-Type":"application/json","X-Dummy-Studio":"1"},
      body:JSON.stringify({ticket}),keepalive:true}).catch(()=>{});
  }
  useEffect(()=>{
    const leave=()=>releasePage();
    const hide=()=>{if(document.hidden&&token.current)void disconnect()};
    const escape=(e:KeyboardEvent)=>{if(e.key==="Escape")Zoom(null)};
    window.addEventListener('pagehide',leave);document.addEventListener("visibilitychange",hide);window.addEventListener("keydown",escape);
    return ()=>{window.removeEventListener('pagehide',leave);document.removeEventListener("visibilitychange",hide);window.removeEventListener("keydown",escape);leave()}
  },[]);
  async function endSession(){
    ++generation.current;resetFrames();
    const ticket=token.current;token.current="";
    if(!ticket)return;
    Payload(p=>({...zero,phase:"closing",mode:p.mode}));
    const out=await api<{message:string;connected:boolean;released?:{boards?:Record<Side,Board>}}>("observe/stop",{ticket});
    if(out.message)throw Error(out.message);
    const closed=out.released?.boards;
    StopNote(out.connected?"本窗口已退出，其他观察客户端仍在读取":closed?.top.closed&&closed?.wrist.closed?
      "已断开，两个摄像头均确认关闭":"已断开只读连接");
  }
  async function disconnect(){
    if(inControl.current)return;
    inControl.current=true;Pending(true);
    try{await endSession();Payload(zero)}
    catch(e){Payload({...zero,phase:"error",message:reasons(e)})}
    finally{Active(false);inControl.current=false;Pending(false)}
  }
  async function connect(mode:"ref"|"dual"){
    if(inControl.current)return;
    inControl.current=true;Pending(true);Run(false);Record(-1);StopNote("");
    try{
      await endSession();
      const id=generation.current;
      StopNote("");Payload({...zero,mode,phase:"checking"});
      const r=await api<{ticket:string}>("observe/start",{mode});
      if(id!==generation.current||document.hidden){
        await api("observe/stop",{ticket:r.ticket});Payload(zero);Active(false);return;
      }
      token.current=r.ticket;Active(true);
      void poll(id,r.ticket)
    }catch(e){Payload({...zero,phase:"error",message:reasons(e)});Active(false)}
    finally{inControl.current=false;Pending(false)}
  }
  async function poll(id:number,ticket:string){
    if(id!==generation.current)return;
    const t0=performance.now();
    try{
      const data=await api<Payload>("observe/poll",{ticket,images:requested.current,after:frameId.current,synchronized:align.current});
      if(id!==generation.current)return;
      if(data.execution_allowed!==false)throw Error("观察会话权限不符，已断开");
      if(["error","off","closing"].includes(data.phase))throw Error(data.message||"观察会话结束，请重新连接");
      const extra=performance.now()-t0;
      if(data.sample&&data.sample.host_age_ms+extra>=300){
        data.phase="stale";data.sample=null;data.message="反馈已过期，实测模型暂时隐藏";
      }
      if(data.sample){
        clearTimeout(stale.current);
        stale.current=window.setTimeout(()=>{
          if(id!==generation.current)return;
          lastPics.current=undefined;frameId.current=-1;
          Payload(p=>({...p,phase:"stale",message:"反馈中断，等待新样本",sample:null,pair:null,images:undefined}));
        },Math.max(1,300-data.sample.host_age_ms-extra));
      }
      if(data.pair&&data.sample&&requested.current&&data.pair.age_ms+extra<200){
        if(data.images){lastPics.current=data.images;frameId.current=data.pair.id}
        if(data.pair.id===frameId.current)data.images=lastPics.current;else data.images=undefined;
        clearTimeout(lostVideo.current);
        lostVideo.current=window.setTimeout(()=>{
          if(id!==generation.current)return;
          lastPics.current=undefined;frameId.current=-1;
          Payload(p=>({...p,pair:null,images:undefined}));
        },Math.max(1,200-data.pair.age_ms-extra));
      }else{
        data.images=undefined;data.pair=null;frameId.current=-1;lastPics.current=undefined;
      }
      Payload(data);
      const interval=["watch","dual"].includes(data.phase)?55:data.phase==="sleep"?104:168;
      timer.current=window.setTimeout(()=>void poll(id,ticket),Math.max(12,interval-extra))
    }catch(e){
      if(id!==generation.current)return;
      ++generation.current;token.current="";resetFrames();Active(false);
      Payload({...zero,phase:"error",message:reasons(e)});
      api("observe/stop",{ticket}).catch(()=>{});
    }
  }
  const historical=visible&&record>=0&&config!==null;
  const source=historical?{...zero,phase:"record",sample:historyFrame(config!.history.rows[record],record,model)}:payload;
  const angleKey=(synchronized&&visible&&source.pair?.q?source.pair.q:source.sample?.q)?.join(",");
  const measured=useMemo<Waypoint|undefined>(()=>angleKey?{name:"测量",q:angleKey.split(",").map(Number),gap:25}:undefined,[angleKey]);
  function enterHistory(){
    if(!active&&!pending&&config){Run(false);Record(0);StopNote("")}
  }
  function historyToggle(){
    if(!config||!historical)return;
    if(record===config.history.rows.length-1)Record(0);
    Run(!running);
  }
  return {config,data:source,measured,overlay,Overlay,cast,Cast,showGrid,Grid,zoom,Zoom,record,Record,running,Run,stopNote,
    historical,enterHistory,historyToggle,pending,active,disconnect,connect,synchronized,Sync}
}
export type Observer=ReturnType<typeof useObservation>;
