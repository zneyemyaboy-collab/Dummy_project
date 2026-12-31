// 从工作台运动网格提取手机资产。保留 CAD 法线、局部遮蔽与每个夹爪铰点，不复制高模。
import {readFileSync,writeFileSync} from 'node:fs';
import {gunzipSync,gzipSync} from 'node:zlib';
import {fileURLToPath} from 'node:url';
import meshoptimizer from 'meshoptimizer';

const dir=fileURLToPath(new URL('../dummy_studio/assets/',import.meta.url));
const src=gunzipSync(readFileSync(dir+'arm.bin.gz'));
const model=JSON.parse(readFileSync(dir+'model.json','utf8'));
if(model.bytes!==src.byteLength)throw Error("模型索引已过期");
const ops=meshoptimizer.MeshoptSimplifier;
await ops.ready;
let length=0;
const chunks=[];
function pack(data){
  const pad=(4-length%4)%4;
  if(pad){chunks.push(Buffer.alloc(pad));length+=pad;}
  const at=length;
  chunks.push(Buffer.from(data.buffer,data.byteOffset,data.byteLength));
  length+=data.byteLength;
  return at;
}
let movingTriangles=0;
const parts=model.parts.map(({name,link,side,shade,motion,...part})=>{
  const p=part.lod||part;
  const read=(type,k,n)=>new type(src.buffer,src.byteOffset+p[k],n);
  const vertices=read(Int16Array,"xyz",p.v*3);
  const xyz=Float32Array.from(vertices,x=>x/100);
  const idx=Uint32Array.from(read(p.v<65536?Uint16Array:Uint32Array,"index",p.faces*3));
  const fraction=!name.startsWith("body_") ? .46 : ["red","base","case","motor"].includes(shade) ? .28 :
                   ["bolt","washer","cover","plastic_dark","steel"].includes(shade) ? .135 : .22;
  const count=Math.min(p.faces,Math.max(320,Math.round(fraction*p.faces)));
  const [faces]=ops.simplify(idx,xyz,3,count*3,.018);
  if(!faces.length)throw Error("手机模型缺少 "+name);
  // 低模三角形先编号，所用顶点正好落在高模顶点数组的前缀。两级共用坐标、法线、遮蔽。
  const [baseRemap,used]=ops.compactMesh(faces);
  const positions=new Float32Array(3*used);
  baseRemap.forEach((to,from)=>{
    if(to!==0xffffffff)for(let j=0;j<3;j++)positions[to*3+j]=xyz[from*3+j];
  });
  const [lite]=ops.simplify(faces,positions,3,Math.min(faces.length,3*Math.max(64,Math.round(faces.length/24))),.08);
  const useLod=lite.length>0&&lite.length<faces.length*.94;
  const offset=useLod?lite.length:0;
  const combined=new Uint32Array(offset+faces.length);
  if(useLod)combined.set(lite);
  combined.set(faces,offset);
  const [remap,v]=ops.compactMesh(combined);
  const indices=combined.subarray(offset);
  function keep(original,n){
    const output=new original.constructor(n*v);
    baseRemap.forEach((middle,from)=>{
      if(middle!==0xffffffff)for(let j=0;j<n;j++)output[remap[middle]*n+j]=original[from*n+j];
    });
    return pack(output);
  }
  const attributes={xyz:keep(vertices,3),normal:keep(read(Int16Array,"normal",3*p.v),3),
    occlusion:keep(read(Uint8Array,"occlusion",p.v),1)};
  const partOut={name,link,side,shade,motion,v,faces:indices.length/3,...attributes,
    index:pack(v<65536?Uint16Array.from(indices):indices)};
  if(useLod){
    const secondary=combined.subarray(0,offset);
    const count=secondary.reduce((max,i)=>Math.max(max,i+1),0);
    partOut.lod={...attributes,v:count,faces:offset/3,index:pack(count<65536?Uint16Array.from(secondary):secondary)};
  }
  movingTriangles+=(partOut.lod||partOut).faces;
  return partOut;
});
const {name,units,joints,limits,grip,presets}=model;
const bytes=gzipSync(Buffer.concat(chunks),{level:8});
writeFileSync(dir+'mobile-model.json',JSON.stringify({name,units,joints,limits,grip,presets,parts,bytes:length}));
writeFileSync(dir+'mobile-arm.bin.gz',bytes);
console.log("Mobile V2B:",parts.length,"parts,",parts.reduce((n,p)=>n+p.faces,0),"triangles,",movingTriangles,"in motion,",bytes.length,"bytes");
