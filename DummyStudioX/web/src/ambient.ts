import * as T from 'three';

/**
 * CAD 的连杆级遮蔽在导出时烘焙。这里从当前深度计算跨连杆的短距离遮蔽与台面接触阴影。
 * 仅一个场景绘制通道，深度直接复用。屏幕空间用毫米尺度，缩放时光照半径跟随相机。
 */
export class ContactPass {
  private readonly target:T.WebGLRenderTarget;
  private readonly quad:T.Mesh<T.PlaneGeometry,T.ShaderMaterial>;
  private readonly ui=new T.Scene();
  private readonly flat=new T.OrthographicCamera(-1,1,1,-1,0,1);
  constructor(private renderer:T.WebGLRenderer) {
    const gl=renderer.getContext() as WebGL2RenderingContext;
    const supported=gl.getInternalformatParameter(gl.RENDERBUFFER,gl.RGBA16F,gl.SAMPLES) as Int32Array;
    this.target=new T.WebGLRenderTarget(1,1,{
      depthTexture:new T.DepthTexture(1,1,T.UnsignedIntType),
      depthBuffer:true,type:T.HalfFloatType,minFilter:T.LinearFilter,magFilter:T.LinearFilter,
      samples:Math.min(4,supported?.[0]||0)
    });
    this.quad=new T.Mesh(new T.PlaneGeometry(2,2),new T.ShaderMaterial({
      depthTest:false,depthWrite:false,transparent:false,blending:T.NoBlending,
      uniforms:{
        hdrImage:{value:this.target.texture}, depthImage:{value:this.target.depthTexture},
        pixel:{value:new T.Vector2()}, projection:{value:new T.Vector4()}, shade:{value:1}, night:{value:1}
      },
      vertexShader:'varying vec2 at;void main(){at=uv;gl_Position=vec4(position.xy,0.,1.);}',
      fragmentShader:[
        'uniform sampler2D hdrImage,depthImage;',
        'uniform vec4 projection;uniform vec2 pixel;uniform float shade,night;varying vec2 at;',
        'vec3 positionAt(vec2 p){',
        '  p=(floor(p/pixel)+.5)*pixel;',
        '  float v=textureLod(depthImage,p,0.).r;',
        '  float d=projection.z*projection.w/(projection.w-v*(projection.w-projection.z));',
        '  return vec3((2.*p-1.)*projection.xy,-1.)*d;',
        '}',
        'float obscurance(vec3 center,vec3 dx,vec3 dy){',
        '  vec3 n=normalize(cross(dx,dy));',
        '  if(n.z < -.1 || length(dx)+length(dy)>6.)return 1.;',
        '  float phase=6.2831853*fract(52.982*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715))));',
        '  vec2 axis=vec2(cos(phase),sin(phase));',
        '  vec2 unit=.5/(-center.z*projection.xy);',
        '  float occlusion=0.;',
        '  for(int i=0;i<20;i++){',
        '    float l=(float(i)+.8)*.05;',
        '    vec2 offset=axis*unit*(.67+26.*l*l);',
        '    vec3 v=positionAt(at+offset)-center;',
        '    float len=length(v);',
        '    float facing=max(0.,(dot(n,v)-.16)/(len+.025)-.076);',
        '    occlusion+=facing*(1.-smoothstep(0.,32.,len));',
        '    axis=mat2(-.737369,.67549,-.67549,-.737369)*axis;',
        '  }',
        '  return exp(-occlusion*.245);',
        '}',
        'void main(){',
        '  vec4 data=texture2D(hdrImage,at);',
        '  vec3 loc=positionAt(at);',
        '  float a=clamp(data.a,0.,1.);',
        '  float ao=1.;',
        '  vec3 dx=dFdx(loc),dy=dFdy(loc);',
        '  if(loc.z>-1450. && shade>.5)ao=obscurance(loc,dx,dy);',
        '  vec3 c=data.rgb/max(a,.001);',
        '  if(a>.95)c*=ao;',
        '  gl_FragColor=vec4(c,1.);',
        '  #include <tonemapping_fragment>',
        '  #include <colorspace_fragment>',
        '  vec3 mapped=clamp((gl_FragColor.rgb-.46)*1.045+.46,0.,1.);',
        '  if(a<.95){mapped=mix(c,mapped,a);}',
        '  float contact=(1.-a)*(1.-ao)*.9*smoothstep(-1320.,-1060.,loc.z);',
        '  vec3 finalColor=mix(mix(vec3(.13,.17,.22),vec3(.008,.018,.031),night),mapped,a/max(.00001,a+contact));',
        '  gl_FragColor=vec4(finalColor*(a+contact),a+contact);',
        '}'
      ].join('\n')
    }));
    this.quad.frustumCulled=false;
    this.ui.add(this.quad);
  }
  render(scene:T.Scene,camera:T.PerspectiveCamera){
    const r=this.renderer;
    const w=r.domElement.width,h=r.domElement.height;
    if(w!==this.target.width||h!==this.target.height)this.target.setSize(w,h);
    const u=this.quad.material.uniforms;
    u.pixel.value.set(1/w,1/h);
    u.shade.value=scene.userData.shadow?1:0;
    u.night.value=scene.userData.night?1:0;
    const p=camera.projectionMatrix.elements;
    u.projection.value.set(1/p[0],1/p[5],camera.near,camera.far);
    r.setRenderTarget(this.target);
    r.render(scene,camera);
    r.setRenderTarget(null);
    r.render(this.ui,this.flat);
  }
  dispose(){
    this.quad.geometry.dispose();this.quad.material.dispose();
    this.target.dispose();
  }
}
