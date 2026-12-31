import React,{useEffect,useLayoutEffect,useRef,useState} from "react";
import {createPortal,flushSync} from "react-dom";
import {Check,ChevronDown,LoaderCircle,MonitorSmartphone,Smartphone,Wifi,X} from "lucide-react";
import {QRCodeSVG} from "qrcode.react";
import {api,Program,Plan} from "./model";
import {DeskData,MobileCommand,pathPreview,snapshot} from "./phone-types";
import "./phone-dock.css";

type Address={address:string;name:string};
type Room={url:string;invite:string;pin:string;socket:string;key:string;expires:number;cameras:boolean};
type Peer="idle"|"opening"|"ready"|"connected"|"waiting";
const describe=(e:unknown)=>e instanceof Error?e.message:"同步服务不可用";

export function PhoneDock({data,edit,show,setShow,simplify}:{
  data:DeskData;edit:(m:MobileCommand)=>string|void;show:boolean;setShow:(on:boolean)=>void;simplify:(on:boolean)=>void
}){
  const [addresses,Addresses]=useState<Address[]>([]), [addr,Addr]=useState("");
  const [room,RoomSet]=useState<Room|null>(null),[error,ErrorSet]=useState("");
  const [peer,PeerSet]=useState<Peer>("idle"),[left,Left]=useState(0);
  const [cameras,Cameras]=useState(true);
  const [light,Light]=useState(true);
  useEffect(()=>simplify(peer==="connected"&&light),[peer,light,simplify]);
  const socket=useRef<WebSocket|null>(null), key=useRef(""), generation=useRef(0);
  const current=useRef({data,edit,setShow});
  current.current={data,edit,setShow};
  const online=useRef(false), ack=useRef(0);
  const cache=useRef<{p?:Program;plan?:Plan|null;last?:string;path?:boolean}>({});
  const revision=useRef(0);
  const retry=useRef(0);
  function send(){
    const ws=socket.current;
    if(!online.current||!ws||ws.readyState!==1)return;
    if(ws.bufferedAmount>8192){
      if(!retry.current)retry.current=window.setTimeout(()=>{retry.current=0;send()},16);
      return;
    }
    const d=current.current.data,c=cache.current;
    const packet={type:"state",ack:ack.current,...snapshot(d)};
    const changed=c.p!==d.p||c.plan!==d.plan||c.path!==d.path;
    if(c.p!==d.p)revision.current++;
    const raw=JSON.stringify(packet);
    if(!changed&&c.last===raw)return;
    ws.send(changed?JSON.stringify({...packet,p:d.p,marks:d.plan?.marks??[],
      revision:revision.current,track:d.path?pathPreview(d.plan):null}):raw);
    cache.current={p:d.p,plan:d.plan,path:d.path,last:raw};
  }
  useLayoutEffect(()=>send());
  useEffect(()=>{
    if(!show||room||peer==="opening")return;
    let active=true;
    api<{interfaces:Address[];busy:boolean}>("phone/options",{}).then(v=>{
      if(!active)return;
      Addresses(v.interfaces);
      Addr(prev=>v.interfaces.some(x=>x.address===prev)?prev:v.interfaces[0]?.address||"");
      if(v.busy)ErrorSet("已有另一个窗口在同步，请先在该窗口结束。")
    }).catch(e=>{if(active)ErrorSet(describe(e))});
    return ()=>{active=false}
  },[show,!!room,peer==="opening"]);
  useEffect(()=>{
    if(!show||peer!=="ready"&&peer!=="waiting")return;
    const update=()=>Left(Math.max(0,Math.ceil((deadline.current-Date.now())/1000)));
    update();const h=window.setInterval(update,500);
    return ()=>clearInterval(h)
  },[show,peer]);
  const deadline=useRef(0);
  function cleanup(){
    ++generation.current;online.current=false;
    const ws=socket.current;
    socket.current=null;
    if(ws?.readyState===1)ws.send('{"type":"end"}');
    ws?.close();clearTimeout(retry.current);retry.current=0;
    const prev=key.current;key.current="";
    return prev;
  }
  async function stop(message=""){
    const secret=cleanup();
    PeerSet("idle");RoomSet(null);ErrorSet(message);cache.current={};
    if(secret)await api("phone/stop",{key:secret}).catch(()=>{});
  }
  useEffect(()=>{
    const unload=()=>{cleanup()};
    window.addEventListener("pagehide",unload);
    return ()=>{window.removeEventListener("pagehide",unload);cleanup()}
  },[]);
  async function start(){
    const index=++generation.current;
    try{
      PeerSet("opening");ErrorSet("");
      const r=await api<Room>("phone/start",{address:addr,cameras});
      if(index!==generation.current){void api("phone/stop",{key:r.key}).catch(()=>{});return}
      key.current=r.key;
      const ws=socket.current=new WebSocket(r.socket);
      ws.onopen=()=>ws.send(JSON.stringify({type:"auth",key:r.key}));
      ws.onmessage=event=>{
        if(index!==generation.current)return;
        const reply=JSON.parse(event.data);
        if(reply.type==="ready"){
          deadline.current=Date.now()+r.expires*1000;Left(r.expires);RoomSet(r);PeerSet("ready");
        }else if(reply.type==="peer"){
          if(reply.state==="left"){void stop("手机已结束同步。");return}
          const ok=online.current=reply.state==="connected";
          PeerSet(ok?"connected":"waiting");
          deadline.current=Date.now()+90000;
          ack.current=0;cache.current={};
          if(ok){current.current.setShow(false);send()}
        }else if(reply.type==="expired"){
          void stop("配对已过期，可以重新开启。");
        }else if(reply.type==="command"&&online.current){
          const command=reply as MobileCommand;
          ack.current=command.id;
          let reason="";
          if(Math.abs(Date.now()-command.sent)>500)reason="操作超时，未修改电脑姿态";
          else if(command.revision!==undefined&&(command.revision!==revision.current||
            command.selected!==current.current.data.selected))reason="电脑点位已变化，请核对后重试";
          else flushSync(()=>{reason=current.current.edit(command)||""});
          if(reason)ws.send(JSON.stringify({type:"reject",id:command.id,message:reason}));
          send();
        }
      };
      ws.onclose=()=>{if(index===generation.current)void stop("同步已中断，请重新开启。")};
    }catch(e){if(index===generation.current)void stop(describe(e))}
  }
  const busy=peer==="opening";
  const label=peer==="connected"?"手机已连接":peer==="waiting"?"手机重连中":peer==="ready"?"等待扫码":"手机同步";
  return <>
    <button className={"phone-open "+peer} title={label} aria-label="手机同步" aria-expanded={show}
      onClick={()=>{ErrorSet("");setShow(!show)}}><Smartphone/><span>{peer==="connected"?"已同步":"手机同步"}</span></button>
    {show&&createPortal(<div className="overlay phone-shade" onMouseDown={e=>{if(e.target===e.currentTarget)setShow(false)}}>
      <section className="phone-dialog" role="dialog" aria-modal="true" aria-label="手机同步" onKeyDown={e=>{if(e.key==="Escape")setShow(false)}}>
        <div className="phone-head"><MonitorSmartphone/><h2>{label}</h2>
          <button onClick={()=>setShow(false)} aria-label="收起手机同步"><X/></button></div>
        {!room?<div className="phone-settings">
          <p>手机和电脑连入同一可信局域网，扫码后横屏操作。同步仿真、示教和只读观测，不能操控真机。</p>
          <label htmlFor="phone-network">电脑网络</label>
          <div className="phone-adapter"><Wifi/><select id="phone-network" value={addr} disabled={busy} onChange={e=>Addr(e.target.value)}>
            {addresses.map(o=><option key={o.address} value={o.address}>{o.name}　{o.address}</option>)}
          </select><ChevronDown/></div>
          <label className="phone-check"><input type="checkbox" checked={cameras} disabled={busy} onChange={e=>Cameras(e.target.checked)}/>同步电脑观测页中的双相机画面</label>
          <label className="phone-check"><input type="checkbox" checked={light} disabled={busy} onChange={e=>Light(e.target.checked)}/>联动时简化电脑模型，停下后恢复细节</label>
          <small>{addr==="127.0.0.1"?"只在当前电脑预览，其他设备无法连接。":"本地直连，传输未加密。关闭工作台或结束同步后停止分享。"}</small>
          {error&&<p className="phone-error" role="alert">{error}</p>}
          <button className="primary" disabled={!addr||busy} onClick={start}>{busy?<LoaderCircle className="spin"/>:<Smartphone/>}开启配对</button>
        </div>:<>
          {peer==="ready"?<div className="phone-invite">
            <div className="phone-qr"><QRCodeSVG title="用手机相机扫码连接" value={room.url+"#"+room.invite} size={184} level="M" marginSize={4}/></div>
            <div className="phone-ways"><h3>用手机相机扫码</h3><p>或在手机浏览器输入</p>
              <code>{room.url}</code><p>输入一次性配对码</p>
              <strong className="phone-pin">{room.pin}</strong>
              <small>{left} 秒内有效 · 仅限一台手机</small></div>
          </div>:<div className="phone-connected">
            {peer==="connected"?<Check/>:<LoaderCircle className="spin"/>}
            <p>{peer==="connected"?"两端正在同步。手机可调姿、编排点位和播放轨迹。":("手机暂时离线，等待重连 "+left+" 秒。")}</p>
            <small>{room.cameras?"包含观测页的双相机画面":"不分享相机画面"} · 仅仿真与只读</small>
          </div>}
          {peer==="ready"&&<small className="phone-trouble">若无法打开，请核对两端 Wi-Fi、浏览器的本地网络权限和电脑防火墙。</small>}
          <div className="phone-actions"><button className="secondary" onClick={()=>void stop()}>结束同步</button>
            <button className="primary" onClick={()=>setShow(false)}>收起</button></div>
        </>}
      </section>
    </div>,document.body)}
  </>
}
