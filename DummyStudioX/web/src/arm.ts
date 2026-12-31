import * as T from "three";
import {Model,Part,Waypoint,transforms} from "./model";

import {makeSurface,surfaces} from "./finish";
type Mesh=T.Mesh<T.BufferGeometry,T.MeshStandardMaterial>;
type PartState={meta:Part; item:Mesh; hi:T.BufferGeometry; lo:T.BufferGeometry};

function readMesh(p:Part,b:ArrayBuffer) {
  const geo=new T.BufferGeometry();
  const src=new Int16Array(b,p.xyz,3*p.v);
  const vertices=new Float32Array(src.length);
  for(let i=0;i<src.length;i++)vertices[i]=src[i]/100;
  geo.setAttribute("position",new T.BufferAttribute(vertices,3));
  const nv=p.occlusion!==undefined?new Int16Array(b,p.normal,p.v*3):new Int8Array(b,p.normal,p.v*3);
  geo.setAttribute("normal",new T.BufferAttribute(nv,3,true));
  const shade=p.occlusion!==undefined?new Uint8Array(b,p.occlusion,p.v):new Uint8Array(p.v).fill(255);
  geo.setAttribute("cavity",new T.BufferAttribute(shade,1,true));
  const Idx=p.v<65536?Uint16Array:Uint32Array;
  geo.setIndex(new T.BufferAttribute(new Idx(b,p.index,p.faces*3),1));
  geo.computeBoundingSphere();
  return geo;
}

export class Arm {
  readonly root=new T.Group();
  readonly links:Record<string,T.Group>={};
  readonly items:PartState[]=[];
  readonly materials=new Map<string,T.MeshStandardMaterial>();
  readonly alert=new T.MeshStandardMaterial({color:0xfb572d,emissive:0x711901,roughness:.42,metalness:.24});
  mark(axis:number){
    for(const {item,meta} of this.items){
      item.material=axis>=0&&item.userData.joint===axis&&meta.shade!=="plastic_dark"?this.alert:this.materials.get(meta.shade)!;
    }
  }
  world:Record<string,T.Matrix4>={};
  low=false;
  constructor(readonly model:Model,readonly ghost:boolean,buffer:ArrayBuffer|null,other?:Arm){
    for(const name of ["base",...model.joints.map(j=>j.child)]){
      const g=new T.Group();
      g.matrixAutoUpdate=false;
      this.root.add(g);
      this.links[name]=g;
    }
    for(const [idx,meta] of model.parts.entries()){
      const lod=(meta as Part&{lod?:Part}).lod;
      const hi=other?other.items[idx].hi:readMesh(meta,buffer!);
      const lo=other?other.items[idx].lo:(lod?readMesh(lod,buffer!):hi);

      const key=ghost?"ghost":meta.shade;
      let mat=this.materials.get(key);
      if(!mat){
        mat=ghost?new T.MeshStandardMaterial({color:0x2586db,transparent:true,opacity:.21,roughness:.63,depthWrite:false,polygonOffset:true,polygonOffsetFactor:2}):makeSurface(key);
        this.materials.set(key,mat);
      }
      const item=new T.Mesh(ghost?lo:hi,mat);
      item.name=meta.name;
      item.castShadow=!ghost;
      item.receiveShadow=!ghost;
      item.userData.link=meta.link;
      item.userData.joint=meta.link==="tcp"?5:meta.link.startsWith("link")?Number(meta.link.slice(4))-1:-1;
      this.links[meta.link].add(item);
      this.items.push({meta,item,hi,lo});
    }
  }

  quality(low:boolean){
    if(this.low===low||this.ghost)return;
    this.low=low;
    for(const p of this.items)p.item.geometry=low?p.lo:p.hi;
  }

  surface(light:boolean,cam:boolean){
    if(!this.ghost){
      for(const [k,v] of this.materials) {
        const base=(surfaces[k]||surfaces.metal)[0];
        v.color.setHex(light&&k==="plastic_dark"?0xe1e5e8:light&&k==="motor"?0x777f88:base);
      }
    }
    for(const p of this.items)if(p.meta.name.startsWith("camera_"))p.item.visible=cam;
  }

  update(pose:Waypoint){
    this.world=transforms(this.model,pose.q);
    for(const [name,group] of Object.entries(this.links)){
      group.matrix.copy(this.world[name]);
      group.matrixWorldNeedsUpdate=true;
    }
    const {length,pivots,standard}=this.model.grip;
    const theta=Math.asin((pose.gap-standard)/(2*length));
    for(const {item,meta} of this.items) {
      if(!meta.motion)continue;
      const s=meta.side;
      if(meta.motion==="finger"){
        item.position.set(0,s*(pivots[0][0]+length*Math.sin(theta)),pivots[0][1]+length*Math.cos(theta));
      }else{
        const [y,z]=pivots[meta.motion==="bar0"?0:1];
        item.position.set(0,s*y,z);
        item.rotation.x=-s*theta;
      }
    }
    this.root.updateMatrixWorld(true);
  }

  dispose(){
    this.alert.dispose();
    this.materials.forEach(m=>m.dispose());
    if(!this.ghost)for(const {hi,lo} of this.items){
      hi.dispose();
      if(hi!==lo)lo.dispose();
    }
  }
}

export function createGrid(){
  // 亚像素抗锯齿，细格 25 mm，粗格 100 mm。
  const mat=new T.ShaderMaterial({
    transparent:true,depthWrite:false,
    uniforms:{night:{value:1},bearing:{value:0},graduations:{value:1},gridOn:{value:1}},
    vertexShader:'varying vec2 uvWorld;void main(){uvWorld=position.xy;gl_Position=projectionMatrix*modelViewMatrix*vec4(position,1.0);}',
    fragmentShader:[
      'varying vec2 uvWorld;',
      'uniform float night,bearing,graduations,gridOn;',
      'float ring(float d,float pix,float halfspan){return 1.-smoothstep(halfspan,halfspan+max(.075,pix),abs(d));}',
      'float division(float phi,float degrees,float r,float px){',
      'float a=6.283185307*degrees/360.;',
      'return ring((fract(phi/a+.5)-.5)*r*a,px,.055);}',
      'float lineAt(vec2 v){vec2 d=max(fwidth(v),vec2(.00001)); vec2 w=abs(fract(v-.5)-.5)/d;',
      'return (1.-min(min(w.x,w.y),1.))*(1.-smoothstep(.20,.55,max(d.x,d.y)));}',
      'void main(){',
      'float fine=lineAt(uvWorld/25.);float coarse=lineAt(uvWorld/100.);',
      'float fade=1.-smoothstep(240.,1040.,length(uvWorld-vec2(45.,0.)));',
      'float a=max(fine*.142,coarse*.26);',
      'vec3 col=vec3(.37,.44,.50);',
      'vec2 axis=abs(uvWorld)/max(fwidth(uvWorld),vec2(.001));',
      'if(axis.x<1.3){col=vec3(.21,.53,.46);a=max(a,.41*(1.-axis.x/1.3));}',
      'if(axis.y<1.3){col=vec3(.85,.32,.26);a=max(a,.44*(1.-axis.y/1.3));}',
      'float r=length(uvWorld),px=max(.065,fwidth(r)),ang=atan(uvWorld.y,uvWorld.x);',
      'float delta=atan(sin(ang-bearing),cos(ang-bearing));',
      'float grad=mix(.66,.99,night)*graduations*(1.-smoothstep(2.5,6.8,px));',
      'if(night>.5){',
      '  a=max(fine*.115,coarse*.215); col=vec3(.35,.58,.78);',
      '  if(axis.y<1.05){col=vec3(.96,.38,.33);a=max(a,.46*(1.-axis.y/1.05));}',
      '  if(axis.x<1.05){col=vec3(.10,.74,.65);a=max(a,.42*(1.-axis.x/1.05));}',
      '  fade=1.-smoothstep(165.,760.,length(uvWorld-vec2(60.,-25.)));',
      '}',
      'a*=fade*gridOn;',
      'vec3 ice=mix(vec3(.08,.44,.78),vec3(.135,.72,1.),night);',
      'float tex=max(ring(r-102.,px,.09)*.25,ring(r-127.,px,.12)*.37);',
      'float ticks=division(ang,2.5,r,px)*ring(r-114.,px,1.8)*.43;',
      'ticks=max(ticks,division(ang,10.,r,px)*ring(r-111.8,px,3.9)*.76);',
      'ticks=max(ticks,division(ang,90.,r,px)*ring(r-114.,px,10.)*.94);',
      'float track=ring(r-119.,px,.32)*.54;',
      'float sector=1.-smoothstep(.0,.39,abs(delta));',
      'float lead=ring(r-119.,px,.85)*sector;',
      'float pointer=ring(delta*r,px,max(0.,(r-119.)*.40))*ring(r-123.,px,4.);',
      'float hot=max(max(lead,pointer),max(ticks,tex));',
      'float glow=exp(-.16*abs(r-119.))*(.085+.29*sector);',
      'float weight=grad*clamp(max(hot,track)+glow,0.,.98);',
      'vec3 c=mix(ice,vec3(.62,.88,1.),(lead+pointer)*night);',
      'gl_FragColor=vec4(mix(col,c,weight/max(.00001,a+weight)),max(a,weight));}'
    ].join('\n')
  });
  const grid=new T.Mesh(new T.PlaneGeometry(2500,2500),mat);
  grid.position.z=.02;
  grid.renderOrder=1;
  return grid;
}

export function shadowSpot(size:number,y:number,opacity:number){
  const board=document.createElement("canvas");
  board.width=board.height=256;
  const ctx=board.getContext("2d")!;
  const g=ctx.createRadialGradient(128,128,0,128,128,128);
  g.addColorStop(0,"rgba(21,31,50,1)");
  g.addColorStop(.48,"rgba(25,37,55,.56)");
  g.addColorStop(.75,"rgba(54,64,80,.16)");
  g.addColorStop(1,"rgba(50,60,74,0)");
  ctx.fillStyle=g;
  ctx.fillRect(0,0,256,256);
  const tex=new T.CanvasTexture(board);tex.colorSpace=T.SRGBColorSpace;
  const p=new T.Mesh(new T.PlaneGeometry(size,y),new T.MeshBasicMaterial({transparent:true,map:tex,opacity,depthWrite:false}));
  p.position.z=.08;p.renderOrder=2;
  return p;
}
