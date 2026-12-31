/**
 * 在未提供 WebGL 2 的虚拟显示器上用同一组 CAD 三角形做透视投影和深度测试。
 * 只画运动网格，保留拾取、相机、变换手柄和轨迹。全程在本机进行。
 */
import * as T from 'three';

export class SoftwareView {
  readonly domElement=document.createElement("canvas");
  private ctx=this.domElement.getContext("2d",{alpha:true})!;
  private pixels:ImageData|null=null;
  private depth=new Float32Array(0);
  private xyzw=new Float32Array(0);
  private height=new Float32Array(0);
  private frame=document.createElement("canvas");
  private image=this.frame.getContext("2d")!;
  private pv=new T.Matrix4();
  private mvp=new T.Matrix4();
  private w=1;
  private h=1;
  private ratio=1;
  private light=new T.Vector3(-.25,-.57,.78).normalize();

  constructor(){
    this.domElement.setAttribute("data-mode","software");
  }
  setPixelRatio(n:number){this.ratio=Math.min(n,1.35)}
  setSize(width:number,height:number,_style:boolean){
    const s=Math.min(this.ratio,Math.sqrt(870000/(width*height)));
    this.w=this.domElement.width=this.frame.width=Math.max(1,Math.round(width*s));
    this.h=this.domElement.height=this.frame.height=Math.max(1,Math.round(height*s));
    this.depth=new Float32Array(this.w*this.h);
    this.pixels=this.image.createImageData(this.w,this.h);
  }
  private project(x:number,y:number,z:number){
    const p=new T.Vector3(x,y,z).applyMatrix4(this.pv);
    return [(p.x+1)*this.w/2,(1-p.y)*this.h/2,p.z];
  }
  private floor(grid:boolean,shadow:boolean,night:boolean,dial:boolean,angle:number){
    const ctx=this.ctx;
    const stroke=(a:number[],b:number[],color:string)=>{
      if(a[2]>=1||b[2]>=1)return;
      ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(a[0],a[1]);ctx.lineTo(b[0],b[1]);ctx.stroke();
    };
    if(grid){
      ctx.lineWidth=1;
      for(let i=-800;i<=800;i+=25){
        const c=night?(i%100===0?"#589bd333":"#589bd31a"):(i%100===0?"#8498aa4a":"#8498aa26");
        for(let k=-800;k<800;k+=100){
          ctx.globalAlpha=Math.max(0,Math.min(1,(740-Math.hypot(k,i))/540));
          stroke(this.project(i,k,0),this.project(i,k+100,0),i?c:"#37857370");
          stroke(this.project(k,i,0),this.project(k+100,i,0),i?c:"#d0645570");
        }
      }
      ctx.globalAlpha=1;
    }
    if(shadow){
      const v=this.project(5,0,0);
      const r=Math.min(this.w,Math.max(20,this.h*.25));
      ctx.save();ctx.translate(v[0],v[1]);ctx.scale(1,.45);
      const g=ctx.createRadialGradient(0,0,1,0,0,r);
      g.addColorStop(0,"#1b273a66");g.addColorStop(1,"#1b273a00");
      ctx.fillStyle=g;ctx.fillRect(-r,-r,2*r,2*r);ctx.restore();
    }
    if(dial){
      const col=night?"#45c9ffc2":"#1e86cd9e";
      const polar=(a:number,r:number)=>this.project(r*Math.cos(a),r*Math.sin(a),0);
      for(let i=0;i<144;i++){
        const a=i*Math.PI/72;
        ctx.lineWidth=1;
        stroke(polar(a,119),polar(a+Math.PI/72,119),col);
        stroke(polar(a,i%4===0?108:113),polar(a,116),col);
      }
      ctx.lineWidth=3;
      stroke(polar(angle,117),polar(angle,129),night?"#bbf5ff":"#1165c2")
    }
  }
  private raster(mesh:T.Mesh, overlay=false){
    const g=mesh.geometry as T.BufferGeometry;
    const mat=mesh.material as T.MeshStandardMaterial;
    if(!mat.visible||!mat.color||mat.opacity<.08||!g.attributes.position)return;
    const v=g.attributes.position.array;
    const normal=g.attributes.normal?.array;
    const ids=g.index?.array;
    const num=g.attributes.position.count;
    if(this.xyzw.length<num*4){
      this.xyzw=new Float32Array(num*4);
      this.height=new Float32Array(num);
    }
    const pa=this.xyzw;
    const proj=this.mvp.multiplyMatrices(this.pv,mesh.matrixWorld).elements;
    const mm=mesh.matrixWorld.elements;
    const sun=this.light.clone().transformDirection(mesh.matrixWorld.clone().invert());
    const normScale=normal instanceof Int8Array?1/127:normal instanceof Int16Array?1/32767:1;
    const ao=g.attributes.cavity?.array;
    const W=this.w,H=this.h,d=this.depth,rgba=this.pixels!.data;
    for(let j=0;j<num;j++){
      const i=j*3,k=j*4,x=v[i],y=v[i+1],z=v[i+2];
      const w=proj[3]*x+proj[7]*y+proj[11]*z+proj[15];
      const wz=mm[2]*x+mm[6]*y+mm[10]*z+mm[14];
      this.height[j]=wz;
      if(w<1){
        pa[k+2]=3;continue;
      }
      pa[k]=((proj[0]*x+proj[4]*y+proj[8]*z+proj[12])/w+1)*W*.5;
      pa[k+1]=(1-(proj[1]*x+proj[5]*y+proj[9]*z+proj[13])/w)*H*.5;
      pa[k+2]=(proj[2]*x+proj[6]*y+proj[10]*z+proj[14])/w-(overlay?1:0);
      pa[k+3]=normal&&!overlay?(.72+.56*Math.max(0,normScale*(normal[i]*sun.x+normal[i+1]*sun.y+normal[i+2]*sun.z)))*(ao?Math.pow(ao[j]/255,.58):1):1;
    }
    const color=mat.color.getHex();
    const red=(color>>16)&255,green=(color>>8)&255,blue=color&255;
    const n=ids?ids.length:num;
    for(let h=0;h<n;h+=3){
      const a=ids?ids[h]*4:h*4,b=ids?ids[h+1]*4:a+4,c=ids?ids[h+2]*4:b+4;
      if(pa[a+2]>=1||pa[b+2]>=1||pa[c+2]>=1)continue;
      const za=this.height[a/4],zb=this.height[b/4],zc=this.height[c/4];
      if(!overlay&&Math.max(za,zb,zc)<0)continue;
      const clip=!overlay&&Math.min(za,zb,zc)<0;
      const ax=pa[a],ay=pa[a+1],bx=pa[b],by=pa[b+1],cx=pa[c],cy=pa[c+1];
      const ex=bx-ax,ey=by-ay,fx=cx-ax,fy=cy-ay;
      const det=ex*fy-fx*ey;
      if(Math.abs(det)<.002)continue;
      const left=Math.max(0,Math.floor(Math.min(ax,bx,cx))),right=Math.min(W-1,Math.ceil(Math.max(ax,bx,cx)));
      const top=Math.max(0,Math.floor(Math.min(ay,by,cy))),bottom=Math.min(H-1,Math.ceil(Math.max(ay,by,cy)));
      if(left>right||top>bottom)continue;
      const zx=pa[b+2]-pa[a+2],zy=pa[c+2]-pa[a+2],z0=pa[a+2];
      const lx=pa[b+3]-pa[a+3],ly=pa[c+3]-pa[a+3],l0=pa[a+3];
      for(let y=top;y<=bottom;y++){
        const dy=y+.5-ay;
        for(let x=left;x<=right;x++){
          const dx=x+.5-ax,u=(dx*fy-dy*fx)/det,v=(ex*dy-ey*dx)/det;
          if(u<0||v<0||u+v>1)continue;
          if(clip&&za*(1-u-v)+zb*u+zc*v<0)continue;
          const pos=y*W+x,z=z0+u*zx+v*zy;
          if(z>d[pos])continue;
          d[pos]=z;
          const k=pos*4;
          const light=l0+lx*u+ly*v;
          rgba[k]=red*light;rgba[k+1]=green*light;rgba[k+2]=blue*light;rgba[k+3]=Math.round(mat.opacity*255);
        }
      }
    }
  }

  private line(line:T.Line){
    const mat=line.material as T.LineBasicMaterial;
    const pos=line.geometry.getAttribute("position");
    if(!pos||!mat.visible||mat.opacity<.08||!mat.color)return;
    const ctx=this.ctx;
    ctx.save();ctx.strokeStyle=mat.color.getStyle();ctx.lineWidth=1.65;ctx.globalAlpha=mat.opacity;
    ctx.beginPath();
    for(let i=0;i<pos.count;i++){
      const p=new T.Vector3().fromBufferAttribute(pos,i).applyMatrix4(line.matrixWorld).applyMatrix4(this.pv);
      const x=(1+p.x)*this.w/2,y=(1-p.y)*this.h/2;
      if(!i||(line instanceof T.LineSegments&&i%2===0))ctx.moveTo(x,y);else ctx.lineTo(x,y);
    }
    ctx.stroke();ctx.restore();
  }

  render(scene:T.Scene,camera:T.Camera){
    if(!this.pixels)return;
    camera.updateMatrixWorld();
    scene.updateMatrixWorld(true);
    this.pv.multiplyMatrices(camera.projectionMatrix,camera.matrixWorldInverse);
    const ctx=this.ctx;
    ctx.clearRect(0,0,this.w,this.h);
    this.floor(scene.userData.grid,scene.userData.shadow,scene.userData.night,scene.userData.dial,scene.userData.bearing);
    const overlays:T.Mesh[]=[],ghost:T.Mesh[]=[],main:T.Mesh[]=[],lines:T.Line[]=[];
    scene.traverseVisible(item=>{
      if(item instanceof T.Mesh){
        const mat=item.material;
        if(!mat.visible||mat.colorWrite===false)return;
        if(mat.isMeshStandardMaterial){
          if(mat.transparent)ghost.push(item);else main.push(item);
        }else if(mat.isMeshBasicMaterial&&!mat.map&&mat.depthTest===false)overlays.push(item);
      }else if(item instanceof T.Line)lines.push(item);
    });
    const layer=(meshes:T.Mesh[],overlay=false)=>{
      if(!meshes.length)return;
      this.depth.fill(2);this.pixels!.data.fill(0);
      for(const mesh of meshes)this.raster(mesh,overlay);
      this.image.putImageData(this.pixels!,0,0);ctx.drawImage(this.frame,0,0);
    };
    layer(main);layer(ghost);
    for(const l of lines)this.line(l);
    layer(overlays,true);
  }
  dispose(){this.pixels=null;this.depth=new Float32Array(0);this.xyzw=new Float32Array(0);this.height=new Float32Array(0)}
}
