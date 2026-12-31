/** 使用线性辐亮度的摄影棚。反射保留窄条轮廓光，视窗背景保持独立。 */
import * as T from 'three';

type Surface=[number,number,number,number?,number?];
// 底色、金属度、粗糙度、清漆、微观纹理强度
export const surfaces:Record<string,Surface>={
  red:[0xb91d1b,.11,.375,.22,.09],
  base:[0x818991,.74,.385,.1,.17], base_foot:[0x353e47,.34,.43,.1,.15],
  plastic_dark:[0x282e36,.31,.406,.17,.15],
  cover:[0x272e38,.26,.425,.08,.21],
  motor:[0x343b45,.64,.34,.12,.17],case:[0x353d46,.23,.45,.04,.17],
  metal:[0x9ca3ae,.85,.32,.07,.15],silver:[0xc9cfd3,.9,.265,.06,.14],
  steel:[0xc3c8cd,.9,.226,.13,.12],
  bolt:[0x9ca2aa,.87,.258,.085,.1],washer:[0x485462,.78,.34,.06,.12],
  socket:[0x11161c,.47,.48,.04,.15],bronze:[0xb28a4d,.83,.325,.11,.08],
  white:[0xf4f5f4,.34,.41],belt:[0x161a1d,.01,.76,0,.16],
  pcb:[0x26413f,.42,.32],pcb_black:[0x18262a,.21,.46,.14,.1],
  lens:[0x123454,.38,.11,.92,.01],lens_inner:[0x131b2c,.28,.08,1,.0],
  pla:[0x252b32,.12,.53,.02,.21],pad:[0xc6cbca,.05,.68,0,.13],
  rubber:[0xdfe3df,.025,.78,0,.16],servo:[0x232932,.2,.44,.06,.09],arm_edge:[0x535e69,.6,.37,.12,.12],
  module_green:[0x24775e,.21,.46],gold:[0xe2ad4d,.88,.26,.08,.1],flex_orange:[0xd67827,.4,.28,.25,.12],
  connector_white:[0xdbdcd8,.15,.41],plastic_black:[0x151b22,.16,.51],ceramic:[0xb99975,.13,.6],
};

export function studioEnvironment(r:T.WebGLRenderer,compact=false) {
  const w=compact?256:768,h=w/2,data=new Float32Array(w*h*4);
  const emitters=[
    // 方位、仰角、宽高、衰减、色温曲线
    [-1.95,.81,1.04,.52,7,4.75,4.58,4.25],
    [.27,.49,.29,.94,8,2.95,3.2,3.57],
    [1.84,.84,1.3,.19,6,5.9,6.4,7.1],
    [-.83,.14,.11,.72,6,1.15,1.24,1.39],
    [-2.92,.15,.13,.77,8,2.75,2.85,3.3],
    [.5,1.5,3.9,.22,4,2.,2.07,2.18]
  ];
  for(let y=0;y<h;y++){
    const lat=((y+.5)/h-.5)*Math.PI;
    const s=Math.sin(lat);
    const fill=.115+.22*Math.max(s,0)+.42*Math.max(-s,0)+.09*Math.exp(-Math.pow((s+.34)/.12,2));
    for(let x=0;x<w;x++){
      const uv=((x+.5)/w-.5)*2*Math.PI;
      const idx=(y*w+x)*4;
      let a=fill,b=fill*1.025,c=fill*1.07;
      for(const [u,v,rx,ry,curve,red,green,blue] of emitters){
        const dx=Math.abs(u-uv);
        const dd=Math.min(dx,Math.PI*2-dx)/rx,dh=Math.abs(lat-v)/ry;
        if(dd>1.8||dh>1.8)continue;
        const q=Math.exp(-Math.pow(dd,curve)-Math.pow(dh,curve));
        a+=red*q;b+=green*q;c+=blue*q;
      }
      data[idx]=a;data[idx+1]=b;data[idx+2]=c;data[idx+3]=1;
    }
  }
  const probe=new T.DataTexture(data,w,h,T.RGBAFormat,T.FloatType);
  probe.mapping=T.EquirectangularReflectionMapping;
  probe.colorSpace=T.LinearSRGBColorSpace;
  probe.needsUpdate=true;
  const filter=new T.PMREMGenerator(r);
  const target=filter.fromEquirectangular(probe);
  probe.dispose();filter.dispose();
  return target;
}

export function makeSurface(key:string){
  const [color,metalness,roughness,clearcoat=0,grain=.08]=surfaces[key]||surfaces.metal;
  const mat=new T.MeshPhysicalMaterial({
    color,metalness,roughness,clearcoat,clearcoatRoughness:Math.max(.08,roughness*.81),
    envMapIntensity:1.0,side:T.DoubleSide,
  });
  mat.customProgramCacheKey=()=>"studio_finish_v3";
  mat.onBeforeCompile=shader=>{
    shader.uniforms.grainLevel={value:grain};
    shader.vertexShader="attribute float cavity; varying float vCavity; varying vec3 vMaterialPoint;\n"+shader.vertexShader
      .replace("#include <begin_vertex>","#include <begin_vertex>\n vCavity=cavity; vMaterialPoint=position;");
    shader.fragmentShader=[
      "uniform float grainLevel; varying float vCavity; varying vec3 vMaterialPoint;",
      "float cellGrain(vec3 p){",
      "  vec3 n=fract(p*vec3(.1031,.1030,.0973));",
      "  n+=dot(n,n.yzx+33.33);return fract((n.x+n.y)*n.z)-.5;",
      "}"
    ].join("\n")+"\n"+shader.fragmentShader
      .replace("#include <roughnessmap_fragment>",[
        "#include <roughnessmap_fragment>",
        "float microVisibility=1.0-smoothstep(.08,.72,length(fwidth(vMaterialPoint)));",
        "float dust=grainLevel*microVisibility*cellGrain(floor(vMaterialPoint*7.2));",
        "roughnessFactor=clamp(roughnessFactor+dust,.055,.96);",
        "diffuseColor.rgb*=1.+dust*.66;"
      ].join("\n"))
      .replace("#include <opaque_fragment>",[
        "outgoingLight*=mix(.025,1.,pow(clamp(vCavity,0.,1.),1.32));",
        "#include <opaque_fragment>"
      ].join("\n"));
  };
  return mat;
}
