import * as T from 'three';
import {OrbitControls} from 'three/examples/jsm/controls/OrbitControls.js';
import {TransformControls} from 'three/examples/jsm/controls/TransformControls.js';
import {RoundedBoxGeometry} from 'three/examples/jsm/geometries/RoundedBoxGeometry.js';
import {studioEnvironment} from './finish';
import {Arm,createGrid,shadowSpot} from './arm';
import {SoftwareView} from './software';
import {ContactPass} from './ambient';
import type {Lens} from './observe';
import type {Theme} from './instruments';
import {Model,Mode,Tool,ViewName,Waypoint,Plan,BoxSpec,Flags,asRpy,transforms,defaultFlags,workPose,crop} from './model';

const colors = [0x417fa5,0xd18e31,0x4c9988,0x8d73ba];
const dirs={iso:[.56,-1.35,.58],front:[0,-1,.004],side:[1,0,.004],top:[0,-.001,1],wrist:[.72,-1.34,.36],base:[.72,-1.66,.67],grasp:[1.25,-.42,.4]};
const axes = [new T.Vector3(1,0,0),new T.Vector3(0,1,0),new T.Vector3(0,0,1)];
const noPose:Waypoint={name:"",q:workPose,gap:25};

export interface StageOptions {
  theme?:Theme;
  measured?:Waypoint; compare?:boolean; lens?:Lens;
  pose:Waypoint; start?:Waypoint; plan:Plan|null; flags:Flags;
  tool:Tool; mode:Mode; boxes:BoxSpec[]; activeBox:number;
  playing:boolean; hot:number; collision:boolean;alertAxis?:number;bench?:boolean;
}
export interface Events {
  drag:(xyz:number[],rpy:number[]|null,end:boolean)=>void;
  select:(j:number)=>void;
  box:(i:number,center:number[],end:boolean)=>void;
  camera:()=>void;
}

function freeGroup(g:T.Object3D){
  g.traverse(obj=>{
    if(obj instanceof T.Mesh||obj instanceof T.Line||obj instanceof T.Points){
      obj.geometry.dispose();
      const materials=Array.isArray(obj.material)?obj.material:[obj.material];
      materials.forEach(m=>{if(m.map)m.map.dispose();m.dispose()});
    }
  });
  g.clear();
}

export class Viewport {
  readonly scene = new T.Scene();
  readonly camera = new T.PerspectiveCamera(31,1,7,6500);
  readonly r: T.WebGLRenderer|SoftwareView;
  readonly orbit:OrbitControls;
  readonly gizmo:TransformControls;
  readonly aim=new T.Object3D();
  readonly boxes=new T.Group();
  readonly trail=new T.Group();
  readonly frustum=new T.Group();
  readonly marker=new T.Group();
  readonly grid=createGrid();
  readonly shadows=new T.Group();
  readonly key=new T.DirectionalLight(0xfff7f1,1.56);
  readonly arm:Arm;
  readonly ghost:Arm;
  readonly environment?:T.WebGLRenderTarget;
  readonly contact?:ContactPass;
  readonly resize:ResizeObserver;
  readonly pickDown=new T.Vector2();
  opts:StageOptions={pose:noPose,plan:null,flags:defaultFlags,tool:"gripper_center",mode:"select",boxes:[],
                     activeBox:-1,playing:false,hot:-1,collision:false};
  active=true;
  moved=false;
  private raf=0;
  private highTimer=0;
  private defaultView=true;
  private fitBench=false;
  private savedCamera?:{position:T.Vector3;target:T.Vector3;standard:boolean};
  private cameraMoving=false;
  private skipPick=false;
  private firstDraw=true;
  private drawCallback:(()=>void)|null=null;
  private qualityFactor=1;
  private flight=0;
  private rim=new T.DirectionalLight(0xdcecff,1.45);
  private bounce=new T.DirectionalLight(0x74baff,0);
  private fill=new T.DirectionalLight(0xf2f7ff,.32);
  private pickingProxy?:T.Mesh<T.BufferGeometry,T.MeshStandardMaterial>;
  private canvas:T.WebGLRenderer["domElement"];

  constructor(private holder:HTMLElement, readonly model:Model, bytes:ArrayBuffer, private events:Events, ready:()=>void,
    private compact=false){
    if(bytes.byteLength!==model.bytes)throw Error("三维资源不完整，请重新打开窗口");
    const canvas=document.createElement("canvas");
    const attrs={alpha:true,antialias:true,powerPreference:"high-performance" as const,preserveDrawingBuffer:false};
    const context=location.search.includes("software=1")?null:canvas.getContext("webgl2",attrs) as WebGL2RenderingContext|null;
    this.r=context?new T.WebGLRenderer({canvas,context,...attrs}):new SoftwareView();
    const r=this.r;
    this.canvas=r.domElement;
    this.canvas.setAttribute("aria-label","Dummy V2B 机械臂三维视图");
    this.canvas.setAttribute("tabindex","0");
    this.holder.appendChild(this.canvas);
    if(r instanceof T.WebGLRenderer){
      r.setClearColor(0x000000,0);
      r.shadowMap.enabled=!compact;
      r.shadowMap.type=T.VSMShadowMap;
      r.toneMapping=T.ACESFilmicToneMapping;r.toneMappingExposure=.93;
      this.environment=studioEnvironment(r,compact);
      this.scene.environment=this.environment.texture;
      this.scene.environmentIntensity=.92;
      if(!compact&&r.extensions.has("EXT_color_buffer_float")&&!location.search.includes("basic=1"))this.contact=new ContactPass(r);
      r.shadowMap.autoUpdate=false;
      r.shadowMap.needsUpdate=true;
    }
    const sky=new T.HemisphereLight(0xe6f2ff,0xe0d4c9,.46);
    sky.position.set(0,0,1);
    const rim=this.rim;rim.position.set(-180,300,430);
    const fill=this.fill;fill.position.set(480,-220,280);
    this.bounce.position.set(150,380,80);
    this.key.position.set(-260,-390,840);
    this.key.target.position.set(70,0,100);
    this.key.castShadow=true;
    this.key.shadow.mapSize.set(768,768);
    this.key.shadow.radius=8.25;
    this.key.shadow.blurSamples=12;
    Object.assign(this.key.shadow.camera,{near:10,far:2200,left:-600,right:600,top:600,bottom:-600});
    this.key.shadow.normalBias=.5;this.key.shadow.bias=-.00015;
    this.scene.add(sky,rim,fill,this.key,this.key.target,this.bounce);
    const floor=new T.Mesh(new T.PlaneGeometry(3000,3000),new T.ShadowMaterial({opacity:.155,color:0x263644,depthWrite:false}));
    floor.receiveShadow=true;floor.renderOrder=2;
    const mask=new T.Mesh(new T.PlaneGeometry(3000,3000),new T.MeshBasicMaterial({colorWrite:false}));
    mask.renderOrder=-1; mask.position.z=-.05;
    const contact=shadowSpot(178,171,.60);
    const spread=shadowSpot(405,280,.15);spread.position.set(51,30,.05);
    this.shadows.add(contact,spread,floor);
    this.arm=new Arm(model,false,bytes);
    // The depth of a blurred shadow needs far fewer triangles than the visible CAD.
    // Retain the full render list and only substitute each mesh during the shadow pass.
    if(r instanceof T.WebGLRenderer&&!location.search.includes("fineShadows=1")){
      const shadows=r.shadowMap, renderShadows=shadows.render.bind(shadows);
      shadows.render=(lights,scene,camera)=>{
        if(scene!==this.scene||!shadows.needsUpdate||this.arm.low||!this.shadows.visible){
          renderShadows(lights,scene,camera);return;
        }
        this.arm.quality(true);
        try{renderShadows(lights,scene,camera)}
        finally{this.arm.quality(false)}
      }
    }
    this.ghost=new Arm(model,true,null,this.arm);
    this.ghost.root.visible=false;
    this.scene.add(this.arm.root,this.ghost.root,this.grid,this.shadows,mask,this.boxes,this.trail,this.aim,this.marker,this.frustum);
    this.frustum.matrixAutoUpdate=false;
    this.camera.up.set(0,0,1);
    this.orbit=new OrbitControls(this.camera,this.canvas);
    this.orbit.minDistance=105;
    this.orbit.maxDistance=3900;
    this.orbit.maxPolarAngle=Math.PI*.5-.002;
    this.orbit.zoomSpeed=1.05;
    this.orbit.rotateSpeed=.82;
    this.orbit.screenSpacePanning=true;
    this.orbit.addEventListener("start",()=>{
      this.cancelFlight();
      this.cameraMoving=true;this.moved=false;
    });
    this.orbit.addEventListener("change",()=>{
      if(this.cameraMoving){
        this.defaultView=false;this.fitBench=false;
        if(!this.moved){this.events.camera();this.moved=true}
      }
      this.draw(true);
    });
    this.orbit.addEventListener("end",()=>{this.cameraMoving=false;this.draw(true)});
    this.gizmo=new TransformControls(this.camera,this.canvas);
    // 纯蓝在深色背景上难以辨认，颜色与坐标及角度输入保持一致。
    const axisColors=new Map<number,number>([[0xff0000,0xff534a],[0x00ff00,0x1deda4],[0x0000ff,0x369aff]]);
    this.gizmo.getHelper().traverse(object=>{
      if(!(object instanceof T.Line || object instanceof T.Mesh))return;
      const m=object.material as T.MeshBasicMaterial;
      if(!m.color)return;
      const rgb=axisColors.get(m.color.getHex());
      if(rgb!==undefined){
        m.color.setHex(rgb);
        if(m.opacity===.5)m.opacity=.33;
      }
    });
    this.gizmo.setSize(.72);
    this.scene.add(this.gizmo.getHelper());
    this.gizmo.addEventListener("change",()=>this.draw(true));
    this.gizmo.addEventListener("dragging-changed",e=>{
      this.orbit.enabled=!e.value;
      if(e.value)this.skipPick=true;
      if(!e.value)this.onDrag(true);
    });
    this.gizmo.addEventListener("objectChange",()=>{if(this.gizmo.dragging)this.onDrag(false)});
    this.canvas.addEventListener("pointerdown",this.down,true);
    this.canvas.addEventListener("pointerup",this.up);
    this.canvas.addEventListener("contextmenu",e=>e.preventDefault());
    this.buildMarker();
    this.drawCallback=ready;
    this.arm.update(noPose);
    this.resize=new ResizeObserver(()=>this.setSize());
    this.resize.observe(this.holder);
    this.setSize();
  }

  private down=(e:PointerEvent)=>{
    this.pickDown.set(e.clientX,e.clientY);
    this.skipPick=e.button!==0;
  }
  private up=(e:PointerEvent)=>{
    if(this.skipPick||this.gizmo.dragging||this.opts.playing||Math.hypot(e.clientX-this.pickDown.x,e.clientY-this.pickDown.y)>4)return;
    const rect=this.canvas.getBoundingClientRect();
    const ray=new T.Raycaster();
    ray.setFromCamera(new T.Vector2(((e.clientX-rect.left)/rect.width)*2-1,1-((e.clientY-rect.top)/rect.height)*2),this.camera);
    // Picking uses the small proxy, leaving the geometry that is drawn untouched.
    const candidates=this.arm.items.filter(p=>p.item.visible);
    const proxy=this.pickingProxy??(this.pickingProxy=new T.Mesh(candidates[0].lo,candidates[0].item.material));
    let nearest=Infinity,joint=-1;
    for(const entry of candidates){
      proxy.geometry=entry.lo;
      proxy.material=entry.item.material;
      proxy.matrixWorld.copy(entry.item.matrixWorld);
      const first=ray.intersectObject(proxy,false)[0];
      if(first&&first.distance<nearest){
        nearest=first.distance;
        joint=entry.meta.link==="k230_camera_optical"?4:entry.item.userData.joint;
      }
    }
    const hit=ray.intersectObjects(this.boxes.children,false)[0];
    if(hit?.object.userData.index!==undefined&&hit.distance<nearest){
      const mesh=hit.object;
      this.events.box(mesh.userData.index,mesh.position.toArray(),true);
    }else this.events.select(joint);
  }

  private buildMarker(){
    const material=new T.MeshBasicMaterial({color:0x57dbff,depthTest:false,transparent:true,opacity:.82});
    const ring=new T.Mesh(new T.TorusGeometry(6,.51,8,60),material);
    ring.renderOrder=10;
    const tip=new T.Mesh(new T.SphereGeometry(1.6,16,8),material);
    tip.renderOrder=11;
    this.marker.add(ring,tip);
    this.marker.visible=false;
  }

  private onDrag(done:boolean){
    if(this.opts.activeBox!==-1){
      this.events.box(this.opts.activeBox,this.aim.position.toArray(),done);
    }else{
      this.events.drag(this.aim.position.toArray(),this.opts.mode==="rotate"?asRpy(this.aim.quaternion):null,done);
    }
  }
  private setSize(){
    const w=this.holder.clientWidth,h=this.holder.clientHeight;
    if(w<1||h<1)return;
    this.qualityFactor=Math.min(Math.max(1.7,(window.devicePixelRatio||1)*1.3),2.4,Math.max(1,Math.sqrt(3800000/(w*h))));
    if(this.compact)this.qualityFactor=Math.min(1.65,Math.max(1,window.devicePixelRatio||1),Math.sqrt(1150000/(w*h)));
    this.r.setPixelRatio(this.qualityFactor);
    this.r.setSize(w,h,false);
    this.camera.aspect=w/h;this.camera.updateProjectionMatrix();
    if(this.defaultView)this.frame("iso",true);
    else if(this.fitBench)this.frame("iso");
    this.draw();
  }
  private cancelFlight(){if(this.flight)cancelAnimationFrame(this.flight);this.flight=0}
  frame(view:ViewName,initial=false,animate=false){
    this.cancelFlight();
    const oldCenter=this.orbit.target.clone(),oldArm=this.camera.position.clone().sub(oldCenter);
    const oldRadius=oldArm.length();
    const direction=new T.Vector3(...dirs[view]).normalize();
    const size=new T.Box3().setFromObject(this.arm.root);
    if(!initial)size.expandByObject(this.boxes);
    const center=size.getCenter(new T.Vector3());
    if(initial)center.set(82,-5,168);
    if(view==="wrist")center.setFromMatrixPosition(this.arm.world.tcp).lerp(new T.Vector3().setFromMatrixPosition(this.arm.world.gripper_center),.37);
    if(view==="base")center.set(0,0,85);
    if(view==="grasp")center.set(195,-2,77);
    this.orbit.target.copy(center);
    this.camera.position.copy(center).addScaledVector(direction,860);
    this.camera.lookAt(center);
    this.camera.updateMatrixWorld(true);
    const inv=this.camera.quaternion.clone().invert();
    let distance=0;
    const fov=Math.tan(this.camera.fov*Math.PI/360);
    for(const x of [size.min.x,size.max.x])for(const y of [size.min.y,size.max.y])for(const z of [Math.max(0,size.min.z),size.max.z]){
      const p=new T.Vector3(x,y,z).sub(center).applyQuaternion(inv);
      distance=Math.max(distance,p.z+Math.max(Math.abs(p.x)/this.camera.aspect,Math.abs(p.y))*1.16/fov);
    }
    if(initial)distance=Math.max(826,838/this.camera.aspect)*(this.compact?1.035:1);
    distance=crop(view==="wrist"?Math.max(408,442/this.camera.aspect):view==="grasp"?Math.max(448,530/this.camera.aspect):view==="base"?430:distance,200,3600);
    const finish=()=>{
      this.orbit.target.copy(center);
      this.camera.position.copy(center).addScaledVector(direction,distance);
      this.orbit.update();
      if(initial||this.fitBench)this.autoFrame();
      this.draw(true);
    };
    this.defaultView=initial;
    this.fitBench=!!this.opts.bench&&view==="iso";
    if(!animate||this.firstDraw||matchMedia("(prefers-reduced-motion: reduce)").matches||this.r instanceof SoftwareView){
      finish();return;
    }
    const begin=performance.now();
    const from=oldArm.normalize();
    const rotate=new T.Quaternion().setFromUnitVectors(from,direction);
    const slide=(now:number)=>{
      const t=crop((now-begin)/380,0,1);
      if(t>=1){this.flight=0;finish();return}
      const h=t*t*(3-2*t);
      this.orbit.target.lerpVectors(oldCenter,center,h);
      const u=from.clone().applyQuaternion(new T.Quaternion().slerp(rotate,h));
      this.camera.position.copy(this.orbit.target).addScaledVector(u,oldRadius+(distance-oldRadius)*h);
      this.orbit.update();this.draw(true);
      this.flight=requestAnimationFrame(slide);
    };
    slide(begin)
  }

  // 初始透视视图只向外补足边界，不随每一轴运动来回缩放。
  // 用户旋转、缩放或平移过的视角保持不变。
  private autoFrame(){
    if((!this.defaultView&&!this.fitBench)||this.gizmo.dragging||this.flight)return;
    const target=this.orbit.target;
    const dir=this.camera.position.clone().sub(target).normalize();
    const inv=this.camera.quaternion.clone().invert();
    const margin=Math.tan(this.camera.fov*Math.PI/360)*.94;
    const v=new T.Vector3();
    let required=0;
    for(const part of this.arm.items){
      if(!part.item.visible)continue;
      if(!part.lo.boundingBox)part.lo.computeBoundingBox();
      const {min,max}=part.lo.boundingBox!;
      for(let i=0;i<8;i++){
        v.set(i&1?max.x:min.x,i&2?max.y:min.y,i&4?max.z:min.z);
        v.applyMatrix4(part.item.matrixWorld).sub(target).applyQuaternion(inv);
        required=Math.max(required,v.z+Math.max(Math.abs(v.x)/this.camera.aspect,Math.abs(v.y))/margin);
      }
    }
    if(required>this.camera.position.distanceTo(target)+2){
      this.camera.position.copy(target).addScaledVector(dir,required*1.035);
      this.orbit.update();
    }
  }

  resetHandle(){this.syncGizmo();this.draw()}

  private syncGizmo(){
    const o=this.opts;
    const mode=o.activeBox>=0?"translate":o.mode;
    if(o.playing||mode==="select"){
      if(this.gizmo.object)this.gizmo.detach();
      return;
    }
    if(this.gizmo.dragging)return;
    if(o.activeBox>=0&&o.boxes[o.activeBox]){
      this.aim.position.fromArray(o.boxes[o.activeBox].center);
      this.aim.quaternion.identity();
    }else{
      const m=o.measured?transforms(this.model,o.pose.q)[o.tool]:this.arm.world[o.tool];
      this.aim.position.setFromMatrixPosition(m);
      this.aim.quaternion.setFromRotationMatrix(m);
    }
    this.gizmo.setSpace(mode==="rotate"?"local":"world");
    this.gizmo.setMode(mode);
    if(!this.gizmo.object)this.gizmo.attach(this.aim);
    this.aim.updateMatrixWorld(true);
  }

  private updatePath(o:StageOptions){
    freeGroup(this.trail);
    if(!o.flags.path||!o.plan)return;
    const pts:T.Vector3[]=[];
    const jump=Math.max(1,Math.ceil(o.plan.rows.length/650));
    const stops=new Set(o.plan.marks);
    const pickup=o.boxes[0]?.style==="cube";
    o.plan.rows.forEach((r,i)=>{
      if(i%jump&&!stops.has(r[0]))return;
      const v=new T.Vector3().setFromMatrixPosition(transforms(this.model,r.slice(1,7))[o.tool]);
      pts.push(v);
      if(stops.has(r[0])&&!pickup){
        const m=new T.Mesh(new T.SphereGeometry(3,12,10),new T.MeshBasicMaterial({color:o.theme==="day"?0x156bc0:0x70edff,transparent:true,depthTest:false}));
        m.position.copy(v);m.renderOrder=7;this.trail.add(m);
      }
    });
    if(pts.length>1){
      const path=new T.Line(new T.BufferGeometry().setFromPoints(pts),new T.LineBasicMaterial({color:o.theme==="day"?0x286fc1:0x36dcff,transparent:true,opacity:.94,depthTest:pickup}));
      path.renderOrder=6;this.trail.add(path);
    }
  }

  private updateBoxes(o:StageOptions){
    if(this.boxes.children.length!==o.boxes.length||this.boxes.children.some((m,i)=>m.userData.style!==o.boxes[i].style)){
      freeGroup(this.boxes);
      o.boxes.forEach((box,i)=>{
        const cube=box.style==="cube";
        const g=cube?new RoundedBoxGeometry(1,1,1,3,.044):new T.BoxGeometry(1,1,1);
        const mat=new T.MeshStandardMaterial({color:colors[i%4],roughness:cube?.36:.65,metalness:cube?.32:.14});
        if(cube){
          const canvas=document.createElement("canvas");canvas.width=canvas.height=512;
          const c=canvas.getContext("2d")!;
          c.fillStyle="#fff";c.fillRect(0,0,512,512);
          c.strokeStyle="#c2dbec";c.lineWidth=4;c.lineJoin="round";
          c.beginPath();c.roundRect(38,38,436,436,16);c.stroke();
          c.strokeStyle="#abcce7";c.lineWidth=6;
          for(const x of [-1,1])for(const y of [-1,1]){
            c.beginPath();c.moveTo(256+x*131,256+y*191);c.lineTo(256+x*191,256+y*191);c.lineTo(256+x*191,256+y*131);c.stroke();
          }
          c.beginPath();c.arc(256,256,49,0,2*Math.PI);c.stroke();
          c.beginPath();c.moveTo(194,256);c.lineTo(318,256);c.moveTo(256,194);c.lineTo(256,318);c.stroke();
          mat.map=new T.CanvasTexture(canvas);mat.map.colorSpace=T.SRGBColorSpace;mat.map.anisotropy=4;
        }
        const mesh=new T.Mesh(g,mat);
        mesh.castShadow=mesh.receiveShadow=true;
        mesh.userData.index=i;
        mesh.userData.style=box.style;
        const guides:T.Vector3[]=[];
        if(box.style==="goal"){
          for(const x of [-1,1])for(const y of [-1,1]){
            const corner=new T.Vector3(x*.5,y*.5,.56);
            guides.push(new T.Vector3(x*.23,y*.5,.56),corner,corner,new T.Vector3(x*.5,y*.23,.56));
          }
          guides.push(new T.Vector3(-.11,0,.56),new T.Vector3(.11,0,.56),new T.Vector3(0,-.11,.56),new T.Vector3(0,.11,.56));
        }
        const edge=new T.LineSegments(guides.length?new T.BufferGeometry().setFromPoints(guides):new T.EdgesGeometry(g,30),new T.LineBasicMaterial({color:0xc9eaff}));
        mesh.add(edge); this.boxes.add(mesh);
      });
    }
    o.boxes.forEach((b,i)=>{
      const m=this.boxes.children[i] as T.Mesh<T.BoxGeometry,T.MeshStandardMaterial>;
      m.position.fromArray(b.center);m.scale.fromArray(b.size);
      const goal=b.style==="goal";
      if(b.rotation){
        const [w,x,y,z]=b.rotation;
        m.quaternion.set(x,y,z,w).normalize()
      }else m.quaternion.identity();
      m.material.color.setHex(o.collision?0xc54334:goal?0x1ccba2:b.style==="cube"?0x1481c9:colors[i%4]);
      m.material.emissive.setHex(goal?0x12846b:b.style==="cube"?0x02182f:0x000000);
      m.material.transparent=goal;m.material.opacity=goal?.24:1;
      m.material.depthWrite=!goal;m.castShadow=!goal;
      const edge=m.children[0] as T.LineSegments<T.EdgesGeometry,T.LineBasicMaterial>;
      edge.visible=i===o.activeBox||goal;
      edge.material.color.setHex(goal?0x20e3ad:0xc9eaff);
    });
    this.boxes.updateMatrixWorld(true);
  }

  private updateFrustum(lens:Lens){
    freeGroup(this.frustum);
    const k=lens.matrix,z=210;
    const points=[[0,0],[lens.width,0],[lens.width,lens.height],[0,lens.height]].map(([u,v])=>
      new T.Vector3((u-k[0][2])/k[0][0]*z,(v-k[1][2])/k[1][1]*z,z));
    const list:T.Vector3[]=[];
    const zero=new T.Vector3();
    points.forEach((p,i)=>list.push(zero,p,p,points[(i+1)%4]));
    const line=new T.LineSegments(new T.BufferGeometry().setFromPoints(list),
       new T.LineBasicMaterial({color:0x008565,depthWrite:false,transparent:true,opacity:.87}));
    line.renderOrder=5;
    const panel=new T.BufferGeometry().setFromPoints([points[0],points[1],points[2],points[0],points[2],points[3]]);
    const target=new T.Mesh(panel,new T.MeshBasicMaterial({color:0x2bb793,transparent:true,opacity:.13,side:T.DoubleSide,depthWrite:false}));
    this.frustum.add(line,target);
  }
  set(o:StageOptions){
    const prev=this.opts;
    if(o.bench&&!prev.bench){
      this.cancelFlight();
      this.savedCamera={position:this.camera.position.clone(),target:this.orbit.target.clone(),standard:this.defaultView};
      this.defaultView=false;
    }else if(!o.bench&&this.savedCamera){
      this.cancelFlight();
      this.fitBench=false;this.defaultView=this.savedCamera.standard;
      this.orbit.target.copy(this.savedCamera.target);
      this.camera.position.copy(this.savedCamera.position);
      this.savedCamera=undefined;
      this.orbit.update();
    }
    this.opts=o;
    const measured=o.measured;
    const actual=measured??o.pose;
    const night=o.theme!=="day";
    if(o.theme!==prev.theme||this.firstDraw){
      this.rim.color.setHex(night?0xa1d4ff:0xdcecff);
      this.rim.intensity=night?2.45:1.45;
      this.fill.intensity=night?.74:.32;
      this.bounce.intensity=night?1.7:0;
      this.key.intensity=night?1.62:1.56;
      this.scene.environmentIntensity=night?.96:.92;
      this.scene.userData.night=night;
      this.grid.material.uniforms.night.value=night?1:0;
      const shadow=this.shadows.children[2] as T.Mesh<T.PlaneGeometry,T.ShadowMaterial>;
      shadow.material.opacity=night?.38:.155;
      shadow.material.color.setHex(night?0x01070e:0x263644);
    }
    this.grid.material.uniforms.bearing.value=actual.q[0]*Math.PI/180;
    this.scene.userData.bearing=actual.q[0]*Math.PI/180;
    const armChanged=actual!==(prev.measured??prev.pose)||this.firstDraw;
    if(this.r instanceof T.WebGLRenderer&&(armChanged||o.boxes!==prev.boxes||o.flags!==prev.flags||this.firstDraw)){
      this.r.shadowMap.needsUpdate=true;
    }
    if(armChanged){
      this.arm.update(actual);
      this.autoFrame();
    }
    const reference=measured?o.pose:o.start;
    const show=(measured?o.compare:o.flags.ghost)&&!!reference&&
      (reference.q.some((q,i)=>Math.abs(q-actual.q[i])>.05)||Math.abs(reference.gap-actual.gap)>.1);
    this.ghost.root.visible=!!show;
    if(show&&reference)this.ghost.update(reference);
    this.frustum.visible=!!o.lens;
    if(o.lens){
      if(o.lens!==prev.lens||!this.frustum.children.length)this.updateFrustum(o.lens);
      this.frustum.matrix.copy(this.arm.world.k230_camera_optical);
      this.frustum.matrixWorldNeedsUpdate=true;
    }
    if(o.flags!==prev.flags||this.firstDraw){
      this.arm.surface(o.flags.shell,o.flags.camera);
      this.ghost.surface(o.flags.shell,o.flags.camera);
      this.grid.visible=o.flags.grid||o.flags.dial;
      this.grid.material.uniforms.gridOn.value=o.flags.grid?1:0;
      this.grid.material.uniforms.graduations.value=o.flags.dial?1:0;
      this.scene.userData.dial=o.flags.dial;
      this.shadows.visible=o.flags.shadow;
      this.scene.userData.grid=o.flags.grid;
      this.scene.userData.shadow=o.flags.shadow;
      this.key.castShadow=o.flags.shadow&&!this.compact;
      if(!o.flags.fast)this.arm.quality(false);
    }
    if(o.alertAxis!==prev.alertAxis){
      this.arm.mark(o.alertAxis??-1);
      for(const child of this.marker.children)(child as T.Mesh<T.BufferGeometry,T.MeshBasicMaterial>).material.color.setHex(
        (o.alertAxis??-1)>=0?0xff6444:0x57dbff);
    }
    this.marker.visible=o.hot>=0&&o.hot<6&&!o.playing&&o.mode==="select";
    if(this.marker.visible){
      const world=o.measured?transforms(this.model,o.pose.q):this.arm.world;
      const frame=world["link"+(o.hot+1)];
      this.marker.position.setFromMatrixPosition(frame);
      this.marker.quaternion.setFromRotationMatrix(frame);
      this.marker.scale.setScalar([1.55,1.08,1.06,.93,.82,.68][o.hot]);
      if(o.hot===5)this.marker.position.setFromMatrixPosition(world.tcp);
      if(o.hot===0)this.marker.position.z=80;
      if(this.compact)this.marker.scale.multiplyScalar(1.75);
    }
    if(o.plan!==prev.plan||o.flags.path!==prev.flags.path||o.tool!==prev.tool||o.theme!==prev.theme)this.updatePath(o);
    if(o.boxes!==prev.boxes||o.activeBox!==prev.activeBox||o.collision!==prev.collision)this.updateBoxes(o);
    this.syncGizmo();
    this.draw(armChanged||o.pose!==prev.pose||o.playing||o.boxes!==prev.boxes);
  }
  private compass(){
    this.camera.updateMatrixWorld();
    if(this.compact)return;
    this.positionInstruments();
    const target=this.holder.parentElement?.querySelector<HTMLElement>(".compass");
    if(!target)return;
    const inv=this.camera.quaternion.clone().invert();
    axes.forEach((a,i)=>{
      const end=a.clone().applyQuaternion(inv);
      const x=end.x*36,y=-end.y*36;
      const item=target.children[i] as HTMLElement;
      if(!item)return;
      item.style.transform="translate("+x+"px,"+y+"px)";
      item.style.zIndex=String(Math.floor(30+end.z*26));
      const line=item.querySelector("i");
      if(line){
        line.style.width=Math.hypot(x,y)+"px";line.style.transform="rotate("+Math.atan2(-y,-x)+"rad)";
      }
    });
  }
  private positionInstruments(){
    const s=this.holder.parentElement!;
    const w=this.holder.clientWidth,h=this.holder.clientHeight;
    const screen=(p:T.Vector3)=>{
      p.project(this.camera);
      return {x:(p.x+1)*w/2,y:(1-p.y)*h/2,show:Math.abs(p.x)<.99&&Math.abs(p.y)<.99&&Math.abs(p.z)<1};
    };
    if(this.marker.visible){
      const {x,y,show}=screen(this.marker.position.clone());
      const r=Math.min(92,Math.min(w,h)*.172);
      s.style.setProperty("--ring-x",crop(x,r+7,w-r-7)+"px");
      s.style.setProperty("--ring-y",crop(y,r+5,h-r-14)+"px");
      s.style.setProperty("--ring-size",r*2+"px");
      s.classList.toggle("ring-clipped",!show);
    }
    const p=this.arm.world[this.opts.tool];
    if(p){
      const {x,y,show}=screen(new T.Vector3().setFromMatrixPosition(p));
      s.style.setProperty("--probe-x",x+"px");
      s.style.setProperty("--probe-y",y+"px");
      // 以机械臂、相机和手指的投影为避让点，标注在四个象限中择空放置。
      const supports=["link1","link2","link3","link4","tcp","gripper_center","k230_camera_optical"]
        .map(k=>screen(new T.Vector3().setFromMatrixPosition(this.arm.world[k])));
      for(const side of [-1,1])for(const depth of [47,88,122,141]){
        const spread=depth>100?this.opts.pose.gap/2+9:27;
        supports.push(screen(new T.Vector3(0,side*spread,depth).applyMatrix4(this.arm.world.tcp)))
      }
      let score=Infinity,left=false,down=false;
      for(const sx of [1,-1])for(const sy of [-1,1]){
        const cx=x+sx*116,cy=y+sy*34;
        const edge=cx<68||cx>w-64||cy<48||cy>h-78||(cx<130&&cy<76)||(cx>w-140&&cy<116);
        if(edge)continue;
        let hit=(sx<0?2:0)+(sy>0?1:0);
        for(const a of supports){
          if(!a.show)continue;
          const dx=Math.max(0,Math.abs(cx-a.x)-52),dy=Math.max(0,Math.abs(cy-a.y)-26);
          hit+=Math.max(0,1-Math.hypot(dx,dy)/44)*8;
        }
        if(hit<score){score=hit;left=sx<0;down=sy>0}
      }
      s.classList.toggle("hide-probe",!show||h<290||w<540||score>21);
      s.classList.toggle("probe-left",left);
      s.classList.toggle("probe-down",down);
    }
    const plane=this.orbit.target.clone().applyMatrix4(this.camera.matrixWorldInverse);
    const unitsPerPx=2*Math.abs(plane.z)*Math.tan(this.camera.fov*Math.PI/360)/h;
    const unit=[5,10,20,25,50,100,200,250,500,1000].find(u=>u/unitsPerPx>=55)??1000;
    const scale=s.querySelector<HTMLElement>(".stage-scale");
    if(scale){scale.style.width=(unit/unitsPerPx)+"px";scale.dataset.label=unit+" mm"}
  }
  private draw(low=false){
    if(!this.active)return;
    if(low&&(this.opts.flags.fast===true||this.r instanceof SoftwareView)){
      this.arm.quality(true);
      clearTimeout(this.highTimer);
    }
    if(!this.raf)this.raf=requestAnimationFrame(()=>{
      this.raf=0;
      if(!this.active)return;
      this.compass();
      if(this.contact)this.contact.render(this.scene,this.camera);
      else this.r.render(this.scene,this.camera);
      this.firstDraw=false;
      // 从实际绘制结束再计时，慢设备不会在首帧还没画出来时就反复切回高模。
      if(this.arm.low&&!this.opts.playing){
        clearTimeout(this.highTimer);
        this.highTimer=window.setTimeout(()=>{
          if(!this.active||this.opts.playing)return;
          this.arm.quality(false);this.draw();
        },this.r instanceof SoftwareView?550:this.compact?260:160);
      }
      if(this.drawCallback){this.drawCallback();this.drawCallback=null}
    });
  }

  dispose(){
    this.cancelFlight();
    this.active=false;
    this.resize.disconnect();this.orbit.dispose();this.gizmo.dispose();
    cancelAnimationFrame(this.raf);clearTimeout(this.highTimer);
    this.arm.dispose();this.ghost.dispose();
    this.scene.remove(this.arm.root,this.ghost.root,this.gizmo.getHelper());
    freeGroup(this.scene);
    this.environment?.dispose();
    this.contact?.dispose();
    this.r.dispose();
    this.canvas.removeEventListener("pointerdown",this.down,true);
    this.canvas.removeEventListener("pointerup",this.up);
    this.canvas.remove();
  }
}
