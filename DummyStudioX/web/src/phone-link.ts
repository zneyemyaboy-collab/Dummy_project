import {Matrix4} from "three";
import type {Model} from "./model";
import type {Catalog,MobileCommand,SharedState} from "./phone-types";

export type Phase="pin"|"joining"|"live"|"retry"|"ended";
export type Pair={top:string;wrist:string;number:number;stamp:number};
export type Feedback={
  phase:Phase;reason:string;state?:SharedState;model?:Model;bytes?:ArrayBuffer;
  lag?:number;ackMs?:number;renderError?:string;message?:string;video?:Pair;cameras:boolean;
};
const root="ws://"+location.host;
const ticketName="dsx.paired.v1";
function saved(){
  try{return sessionStorage.getItem(ticketName)||""}catch{return ""}
}
function save(key:string){
  try{if(key)sessionStorage.setItem(ticketName,key);else sessionStorage.removeItem(ticketName)}catch{}
}
const invite=location.hash.slice(1);
if(invite){history.replaceState(null,"",location.pathname);save("")}

export class PhoneLink {
  private ws?:WebSocket;
  private camera?:WebSocket;
  private key="";
  private timer=0;
  private videoTimer=0;
  private retry=0;
  private sampleTimer=0;
  private notification=0;
  private until=0;
  private last=0;
  private lastTick=0;
  private offset=0;
  private times:{lag:number;offset:number}[]=[];
  private seq=0;
  private catalog?:Catalog;
  private sent=new Map<number,number>();
  private active?:SharedState;
  private jobs=new Map<number,{id:number;value:number}>();
  private signal:Feedback={phase:"joining",reason:"",cameras:false};
  private refreshModel?:AbortController;
  private armedAt=0;
  private frozen=false;
  constructor(private update:(f:Feedback)=>void){}
  private set(delta:Partial<Feedback>){
    this.signal={...this.signal,...delta};this.update(this.signal);
  }
  start(){
    const key=invite||saved();
    if(key)this.join(key,!!saved());
    else this.set({phase:"pin"});
    window.addEventListener("pageshow",this.focus);
    document.addEventListener("visibilitychange",this.focus);
    window.addEventListener("online",this.focus);
  }
  private focus=()=>{
    if(document.hidden){this.jobs.clear();this.hideVideo();return}
    if(this.signal.phase==="retry"){clearTimeout(this.retry);this.resume()}
    if(this.ws?.readyState===1&&this.signal.phase==="live"){
      if(performance.now()-this.last>2450){this.ws.close();return}
      this.ping();
    }
  }
  dispose(){
    window.removeEventListener("pageshow",this.focus);
    window.removeEventListener("online",this.focus);
    document.removeEventListener("visibilitychange",this.focus);
    clearTimeout(this.retry);clearTimeout(this.notification);clearTimeout(this.sampleTimer);
    clearInterval(this.timer);this.refreshModel?.abort();
    this.hideVideo();this.camera?.close();this.ws?.close();this.ws=undefined;
  }
  private ping(){
    if(this.ws?.readyState===1)this.ws.send(JSON.stringify({type:"ping",sent:performance.now()}));
  }
  private syncClock(sent:number,now:number){
    const end=performance.now(),lag=Math.max(0,end-sent);
    this.times=[...this.times.slice(-7),{lag,offset:now-(sent+end)*.5}];
    const best=this.times.reduce((a,b)=>a.lag<b.lag?a:b);
    this.offset=best.offset;
    this.set({lag});
  }
  private resume(){
    if(performance.now()>this.until){this.reset("连接已过期，请在电脑重新配对");return}
    this.join(this.key,true);
  }
  join(credential:string,resume=false){
    clearTimeout(this.retry);clearInterval(this.timer);
    const previous=this.ws;
    if(resume)this.key=credential;
    this.catalog=undefined;this.active=undefined;this.jobs.clear();this.times=[];this.sent.clear();
    this.set({phase:resume?"retry":"joining",state:undefined,reason:"",lag:undefined,ackMs:undefined});
    const ws=this.ws=new WebSocket(root+"/control");
    previous?.close();
    const start=performance.now();
    if(!this.until)this.until=start+88000;
    ws.onopen=()=>{
      if(ws!==this.ws)return;
      this.armedAt=performance.now();
      ws.send(JSON.stringify({type:"auth",key:credential}));
    };
    ws.onmessage=event=>{
      if(ws!==this.ws)return;
      const msg=JSON.parse(event.data);
      this.last=performance.now();
      if(msg.type==="paired"){
        this.key=msg.session;save(this.key);this.until=0;this.lastTick=this.last;
        this.syncClock(this.armedAt,msg.now);
        this.set({phase:"live",cameras:!!msg.cameras});
        this.ping();
        if(!this.signal.model)void this.loadModel();
        if(msg.cameras)this.openCamera();
      }else if(msg.type==="state"){
        if(msg.p)this.catalog={p:msg.p,marks:msg.marks,track:msg.track,revision:msg.revision};
        if(!this.catalog)return;
        const begin=this.sent.get(msg.ack);
        if(begin!==undefined)this.signal={...this.signal,ackMs:this.last-begin};
        for(const id of this.sent.keys())if(id<=msg.ack)this.sent.delete(id);
        this.active={...msg,...this.catalog};
        this.display();
      }else if(msg.type==="pong"){
        this.syncClock(msg.sent,msg.now);
      }else if(msg.type==="reject"){
        this.sent.delete(msg.id);
        for(const [axis,job] of this.jobs)if(job.id===msg.id)this.jobs.delete(axis);
        this.display();this.notify(msg.message||"操作未完成");
      }
    };
    ws.onclose=e=>{
      if(this.ws!==ws)return;
      this.ws=undefined;clearInterval(this.timer);clearTimeout(this.sampleTimer);
      this.refreshModel?.abort();this.camera?.close();this.hideVideo();
      this.jobs.clear();this.active=undefined;
      if([4401,4403,4408].includes(e.code)){
        const why=e.code===4403?"配对码尝试次数已用完，请扫二维码":e.code===4408?"配对已过期，请在电脑重新开启":"配对码无效或已使用";
        this.reset(why,"pin");return;
      }
      if(e.code===4409&&!resume){this.reset("已有手机连接，请先在电脑结束同步","pin");return}
      if(this.key&&!this.frozen&&e.code!==1001&&e.code!==4410){
        if(!this.until)this.until=performance.now()+88000;
        this.set({phase:"retry",state:undefined});
        this.retry=window.setTimeout(()=>this.resume(),e.code===4409?650:400);
      }else this.reset("同步已结束，请在电脑重新开启配对");
    };
    this.timer=window.setInterval(()=>{
      if(this.ws!==ws)return;
      if(this.signal.phase!=="live"){
        if(performance.now()-start>5000)ws.close();
        return;
      }
      // 首次着色器编译或系统挂起也能阻塞 JS。恢复后先发一次探测，不把主线程停顿误判成掉线。
      const now=performance.now(),paused=now-this.lastTick>1500;
      this.lastTick=now;
      if(!paused&&now-this.last>2400){ws.close();return}
      this.ping();
      if(this.signal.cameras&&!this.camera)this.openCamera();
    },650);
  }
  leave(){
    this.frozen=true;
    if(this.ws?.readyState===1)this.ws.send('{"type":"leave"}');
    this.ws?.close();this.reset("已断开手机同步");
  }
  private reset(reason:string,phase:Phase="ended"){
    this.key="";save("");this.catalog=undefined;this.active=undefined;
    clearTimeout(this.retry);clearTimeout(this.sampleTimer);this.hideVideo();
    this.until=0;this.jobs.clear();
    this.set({phase,state:undefined,lag:undefined,model:undefined,bytes:undefined,reason});
  }
  notify(text:string){
    clearTimeout(this.notification);
    this.set({message:text});
    this.notification=window.setTimeout(()=>this.set({message:""}),2400);
  }
  async loadModel(){
    this.refreshModel?.abort();
    const abort=this.refreshModel=new AbortController();
    const fetchData=async (file:string)=>{
      const res=await fetch(file,{cache:"no-store",signal:abort.signal,headers:{"X-Phone-Session":this.key}});
      if(!res.ok)throw Error("模型下载失败");
      return res;
    };
    this.set({renderError:""});
    try{
      const [model,bytes]=await Promise.all([
        fetchData("/model.json").then(r=>r.json() as Promise<Model>),fetchData("/arm.bin").then(r=>r.arrayBuffer())]);
      if(abort.signal.aborted)return;
      if(model.bytes!==bytes.byteLength)throw Error("模型数据不完整");
      model.joints.forEach(j=>j.mat=new Matrix4().set(...j.origin as Parameters<Matrix4["set"]>));
      this.set({model,bytes});
    }catch(e){if(!abort.signal.aborted)this.set({renderError:"模型加载失败"})}
  }
  private time(){return performance.now()+this.offset}
  private display(){
    const raw=this.active;
    if(!raw)return;
    clearTimeout(this.sampleTimer);
    const obs={...raw.obs},s=obs.sample;
    if(s&&s.source!=="record"){
      const rem=s.stamp+300-this.time();
      if(rem<=0){obs.phase="stale";obs.sample=null;obs.pair=null}
      else this.sampleTimer=window.setTimeout(()=>this.display(),Math.ceil(rem));
    }
    if(!obs.pair)this.hideVideo();
    for(const [axis,job] of this.jobs)if(job.id<=raw.ack)this.jobs.delete(axis);
    let pt=raw.pt;
    if(this.jobs.size){
      const q=[...pt.q];let gap=pt.gap;
      for(const [i,{value}] of this.jobs){if(i===6)gap=value;else q[i]=value}
      pt={...pt,q,gap};
    }
    this.set({state:{...raw,pt,obs}});
  }
  get state(){return this.signal.state}
  send(action:string,value?:MobileCommand["value"],i?:number,end?:boolean){
    const ws=this.ws;
    if(!ws||ws.readyState!==1||!this.active||this.signal.phase!=="live"||document.hidden)return false;
    if(performance.now()-this.last>1650||ws.bufferedAmount>4096){
      this.notify("网络繁忙，本次操作未发送");return false;
    }
    const id=++this.seq;
    const packet={type:"command",id,action,value,i,end,at:this.time(),
      revision:this.active.revision,selected:this.active.selected};
    if(this.sent.size>=64){
      this.notify("电脑未响应，正在重新同步");ws.close();return false;
    }
    this.sent.set(id,performance.now());
    ws.send(JSON.stringify(packet));
    if(action==="axis"&&typeof i==="number"&&typeof value==="number"){
      this.jobs.set(i,{id,value});
      this.display();
    }
    return true;
  }
  private hideVideo(){
    clearTimeout(this.videoTimer);
    const pair=this.signal.video;
    if(!pair)return;
    URL.revokeObjectURL(pair.top);URL.revokeObjectURL(pair.wrist);
    this.set({video:undefined});
  }
  private openCamera(){
    if(this.camera||!this.key||this.signal.phase!=="live")return;
    const c=this.camera=new WebSocket(root+"/camera");
    c.binaryType="arraybuffer";
    c.onopen=()=>c.send(JSON.stringify({type:"auth",key:this.key}));
    c.onmessage=event=>{
      if(c!==this.camera||document.hidden||this.signal.phase!=="live")return;
      const data=event.data as ArrayBuffer;
      if(data.byteLength<16)return;
      const header=new DataView(data), stamp=header.getFloat64(0,true);
      const number=header.getUint32(8,true), n=header.getUint32(12,true);
      const ttl=stamp+200-this.time();
      if(ttl<=0||ttl>215||n+16>=data.byteLength||n===0)return;
      const url=(bytes:ArrayBuffer)=>URL.createObjectURL(new Blob([bytes],{type:"image/jpeg"}));
      const top=url(data.slice(16,16+n)),wrist=url(data.slice(16+n));
      const old=this.signal.video;
      this.set({video:{top,wrist,number,stamp}});
      if(old){URL.revokeObjectURL(old.top);URL.revokeObjectURL(old.wrist)}
      clearTimeout(this.videoTimer);
      this.videoTimer=window.setTimeout(()=>this.hideVideo(),Math.ceil(ttl));
    };
    c.onclose=()=>{if(c===this.camera){this.camera=undefined;this.hideVideo()}};
  }
}
