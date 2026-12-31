import { Euler, Matrix4, Quaternion, Vector3 } from "three";

export type Waypoint = { q:number[]; gap:number; name:string };
export type BoxSpec = {name:string; center:number[]; size:number[];rotation?:number[];style?:"cube"|"goal"};
export type Engine = "local" | "moveit";
export type Tool = "tcp" | "gripper_center";
export type Mode = "select" | "translate" | "rotate";
export type ViewName = "iso" | "front" | "side" | "top" | "wrist" | "base" | "grasp";
export type Program = {points:Waypoint[];boxes:BoxSpec[];engine:Engine;speed:number};
export type Plan = {rows:number[][]; marks:number[]; source:Engine; checked:number; recorded?:boolean};
export type RosInfo = {phase:string;note:string;backend:"vm"|"ubuntu"; owned:boolean;attached?:boolean};
export type Info = {app:string; version:string; session:string; revision:number; phone_prompt?:number; ros:RosInfo;observe_available:boolean;execution_allowed:false;observer:{mode:"ref"|"dual";phase:string}|null};
export type Part = {link:string;name:string;v:number;faces:number;index:number;normal:number;occlusion?:number;xyz:number;shade:string;motion:string;side:number};
export type Model = {
  limits:[number,number][]; presets:Record<string,number[]>; parts:Part[]; bytes:number;
  grip:{pivots:number[][];length:number;standard:number};
  joints:{name:string;index:number;parent:string;child:string;origin:number[];mat:Matrix4}[];
};
export type XYZ = { xyz:number[];rpy:number[] };
export type Flags={grid:boolean; path:boolean; axes:boolean; shadow:boolean; camera:boolean; ghost:boolean; shell:boolean; fast:boolean;dial:boolean;probe:boolean};
export const D2R=Math.PI/180;
export const round=(x:number,p=2)=>Math.round(x*10**p)/10**p;
export const crop=(v:number,lo:number,hi:number)=>Math.max(lo,Math.min(hi,v));
export const workPose=[0,-22,98,-15,63,68];
export const uiNames={gripper_center:'夹爪中心',tcp:'法兰中心'};
export const defaultFlags:Flags={grid:true,path:false,axes:true,shadow:true,camera:true,ghost:false,shell:false,fast:false,dial:true,probe:true};
export function demo():Program {
  return { points:[
    {name:"起始位",q:[...workPose],gap:25},
    {name:"左侧观察",q:[-30,-20,108,-5,66,52],gap:25},
    {name:"右侧观察",q:[16,-14,109,8,70,75],gap:25},
    {name:"返回",q:[...workPose],gap:25}],
    engine:"local",speed:15,boxes:[]};
}

export async function api<T>(path:string, body?:unknown):Promise<T>{
  let r:Response;
  try {
    r=await fetch('/api/'+path,body===undefined?{cache:'no-store'}:
      {method:'POST',headers:{'Content-Type':'application/json','X-Dummy-Studio':'1'},body:JSON.stringify(body)});
  } catch { throw Error("本机服务已断开，请重新打开 Dummy Studio X"); }
  const res=await r.json();
  if (!r.ok) throw Error(res.error||"无法完成请求");
  return res as T;
}
export async function getModel():Promise<Model> {
  const m=await api<Model>("model");
  m.joints.forEach(j=>j.mat=new Matrix4().set(...j.origin as Parameters<Matrix4["set"]>));
  return m;
}
export function transforms(model:Model,q:number[]){
  const world:Record<string,Matrix4>={base:new Matrix4()};
  const rz=new Matrix4();
  for(const j of model.joints){
    const x=new Matrix4().multiplyMatrices(world[j.parent],j.mat);
    if(j.index>=0)x.multiply(rz.makeRotationZ(q[j.index]*D2R));
    world[j.child]=x;
  }
  return world;
}
export function asRpy(q:Quaternion){
  const r=new Euler().setFromQuaternion(q,"ZYX");
  return [r.x,r.y,r.z].map(x=>x/D2R);
}
export function xyz(m:Matrix4):XYZ {
  return {xyz:new Vector3().setFromMatrixPosition(m).toArray(),rpy:asRpy(new Quaternion().setFromRotationMatrix(m))};
}
export function atTime(plan:Plan,t:number):Waypoint{
  const data=plan.rows;
  let i=0,j=data.length-1;
  while(i+1<j){
    const mid=(i+j)>>1;
    if(data[mid][0]<=t)i=mid;else j=mid;
  }
  const a=data[i],b=data[j],f=crop((t-a[0])/(b[0]-a[0]||1),0,1);
  const mix=(k:number)=>a[k]+(b[k]-a[k])*f;
  return {q:[1,2,3,4,5,6].map(mix),gap:mix(7),name:"预演"};
}
export function timeLabel(t:number,prec=2){
  const v=round(t,prec);
  return Math.floor(v/60).toString().padStart(2,'0')+':'+(v%60).toFixed(prec).padStart(prec?prec+3:2,'0');
}
export function asPython(p:Program){
  const numbers=(v:number[])=>"["+v.map(x=>round(x,6)).join(", ")+"]";
  const port=location.port==="8792"?"":", port="+parseInt(location.port,10);
  const lines=['from dummy_studio import Dummy','', 'arm = Dummy(mode="simulation",', '            engine="'+p.engine+'", speed='+p.speed+port+')',''];
  for (const b of p.boxes) lines.push('arm.add_box('+numbers(b.center)+', '+numbers(b.size)+', name='+JSON.stringify(b.name)+')');
  if(p.boxes.length)lines.push('');
  for (const a of p.points)lines.push('arm.move_j('+numbers(a.q)+',', '           gap='+round(a.gap,3)+', name='+JSON.stringify(a.name)+')');
  lines.push('','arm.preview()','');
  return lines.join('\n');
}

export async function standalone(code:string){
  const response=await fetch("/studio-sdk.py",{cache:"no-store"});
  if(!response.ok)throw Error("未找到本地 SDK，请检查应用文件");
  const sdk=await response.text();
  const action=code.replace("from dummy_studio import Dummy","").trim().split("\n").map(x=>x?"    "+x:"").join("\n");
  return "# -*- coding: utf-8 -*-\n# Dummy Studio X · 仅仿真。请先打开上位机。\n"+
    sdk.trimEnd()+"\n\n\nif __name__ == \"__main__\":\n"+action+"\n";
}

export function download(name:string,data:string,type:string){
  const url=URL.createObjectURL(new Blob([data],{type}));
  const a=document.createElement("a");
  a.href=url;
  a.download=name;
  document.body.append(a);
  a.click();
  a.remove();
  setTimeout(()=>URL.revokeObjectURL(url),15000);
}
