// Small, single-threaded CPU rasterizer for inspection of triangulated CAD.
// Screen inputs x/y px (y down), depth mm towards observer. Output N and component ID.
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <vector>
struct V{float x,y,z; V operator+(V b)const{return {x+b.x,y+b.y,z+b.z};}
 V operator-(V b)const{return {x-b.x,y-b.y,z-b.z};}
 V operator*(float u)const{return {x*u,y*u,z*u};}
};
float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
V unit(V a){return a*(1.0f/sqrtf(std::max(1e-12f,dot(a,a))));}
V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
float sat(float v){return std::max(0.0f,std::min(1.0f,v));}
float line(float v){return v*v;}
#ifdef _WIN32
#define PUBLIC extern "C" __declspec(dllexport)
#else
#define PUBLIC extern "C"
#endif
PUBLIC void draw(int W,int H, float*depth,V*normal,int*group, int count,int num, V*pos,V*view,int32_t*idx,int gid,int perspective){
 std::vector<V> norms(num);std::vector<uint8_t> active(num,0);
 std::vector<int> heads(count,-1),link(num*3,-1);
 for(int f=0;f<num;f++){
  const auto tri=idx+f*3;
  V a=pos[tri[0]],b=pos[tri[1]],c=pos[tri[2]];
  if(std::max(a.x,std::max(b.x,c.x))<0 ||std::min(a.x,std::min(b.x,c.x))>=W||
     std::max(a.y,std::max(b.y,c.y))<0||std::min(a.y,std::min(b.y,c.y))>=H)continue;
  if(perspective && std::max(a.z,std::max(b.z,c.z))>=-.0001f)continue;
  V p=view[tri[0]],q=view[tri[1]],r=view[tri[2]];
  V n=unit(cross(q-p,r-p));if(perspective?dot(n,p)>0:n.z<0)n=n*(-1);
  norms[f]=n;active[f]=1;
  for(int j=0;j<3;j++){int v=tri[j];link[3*f+j]=heads[v];heads[v]=3*f+j;}
 }
 for(int f=0;f<num;f++)if(active[f]){
  auto t=idx+3*f;
  V a=pos[t[0]],b=pos[t[1]],c=pos[t[2]];
  int x0=std::max(0,(int)floorf(std::min({a.x,b.x,c.x})));
  int y0=std::max(0,(int)floorf(std::min({a.y,b.y,c.y})));
  int X=std::min(W-1,(int)ceilf(std::max({a.x,b.x,c.x})));
  int Y=std::min(H-1,(int)ceilf(std::max({a.y,b.y,c.y})));
  float d=(b.y-c.y)*(a.x-c.x)+(c.x-b.x)*(a.y-c.y);
  if(fabsf(d)<.00001)continue;
  V n[3];
  for(int j=0;j<3;j++){
   V n0=norms[f];
   for(int e=heads[t[j]];e>=0;e=link[e]){
    V r=norms[e/3];if(dot(norms[f],r)>.83f)n0=n0+r;
   }n[j]=unit(n0);
  }
  for(int y=y0;y<=Y;y++)for(int x=x0;x<=X;x++){
   float u=((b.y-c.y)*(x+.5f-c.x)+(c.x-b.x)*(y+.5f-c.y))/d;
   float v=((c.y-a.y)*(x+.5f-c.x)+(a.x-c.x)*(y+.5f-c.y))/d;
   float w=1-u-v;
   if(u<-.000005f||v<-.000005f||w<-.000005f)continue;
   float z=perspective?1/(u/a.z+v/b.z+w/c.z):(u*a.z+v*b.z+w*c.z);
   int p=x+y*W;if(z<=depth[p])continue;
   depth[p]=z;group[p]=gid;normal[p]=unit(n[0]*u+n[1]*v+n[2]*w);
  }
 }
}
PUBLIC void light(int W,int H,float*depth,V*normal,int*group,V*col,float*shine,float K,unsigned char*image,int samples){
 V a=unit({-.49f,.8f,.58f}),b=unit({.81f,.3f,.41f}),rim=unit({-.59f,.6f,-.7f});
 V view={0,0,1};
 V h=unit(a+view),h2=unit(b+view);
 std::vector<int> xs,ys;
 for(int s=0;s<samples;s++){
  float r=(float(s)+.5f)/samples; r=(.22f+7.4f*r*r)*K;
  float rad=2.399963f*s;
  xs.push_back(int(roundf(cosf(rad)*r)));ys.push_back(int(roundf(sinf(rad)*r)));
 }
 for(int y=0;y<H;y++)for(int x=0;x<W;x++){
  int p=x+y*W, g=group[p];if(g<=0)continue;
  V n=normal[p];V base=col[g];float met=shine[g];
  float z=depth[p],occ=0,high=0;int edge=0,corner=0;
  for(int i=0;i<samples;i++){
   int xx=x+xs[i], yy=y+ys[i];if(xx<0||xx>=W||yy<0||yy>=H)continue;
   int j=xx+yy*W;
   float dz=depth[j]-z;if(group[j]<=0||dz>24||dz< -24)continue;
   V r={xs[i]/K,-ys[i]/K,dz};float len=sqrtf(dot(r,r));
   if(len>.01f)occ+=sat((dot(n,r)-.038f)/(len+.12f))*sat(1-len/19);
  }
  float ao=1-sat(2.7f*occ/std::max(1,samples))*.8f;
  // narrow bevel/edge highlights, without thick hidden-line outlines
  int D=std::max(1,int(K*.155f+.55f));
  for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++){
   int xx=x+i*D, yy=y+j*D;
   if(xx<0||xx>=W||yy<0||yy>=H)continue;
   int p2=xx+yy*W;float d=z-depth[p2];
   if(group[p2]==0||d>1.2f)edge+=1;
   else if(dot(normal[p2],n)<.67f&&d>-.1f)corner++;
  }
  float dl=sat(dot(n,a)),fl=sat(dot(n,b)),bk=sat(dot(n,rim));
  float diffuse=.52f+.56f*dl+.21f*fl+.24f*bk+.075f*n.y;
  float spec=powf(sat(dot(n,h)),22)*.23f+powf(sat(dot(n,h2)),30)*.22f;
  V refl=n*(2*n.z)-view;
  spec+=.12f*expf(-line((refl.y-.65f)*4))*sat(1.0f-refl.x*.48f);
  spec+=.14f*expf(-line((refl.x-.94f)*12))*sat(.8f+refl.y);
  spec+=.092f*expf(-line((refl.x+.82f)*8))+.08f*expf(-line((refl.y+.73f)*6));
  spec+=.16f*powf(1-sat(n.z),3);
  spec+=.11f*sat((edge+corner)*.34f);
  spec*=met;
  float shade=ao*diffuse;
  float x1=base.x*shade+spec*ao*.95f,x2=base.y*shade+spec*ao,x3=base.z*shade+spec*ao*1.075f;
  unsigned char*out=image+4*p;
  out[0]=(unsigned char)(sat(x1)*255+.5f);out[1]=(unsigned char)(sat(x2)*255+.5f);out[2]=(unsigned char)(sat(x3)*255+.5f);out[3]=255;
 }
}
// Exact line of sight to a target on a surface, not a Z-buffer threshold.
PUBLIC void rays(int n, V*start,V*end,float*hit,int*which,int num,V*abc,int gid){
 for(int i=0;i<n;i++){
  V p=start[i],d=end[i]-p;float dmin=hit[i];
  for(int f=0;f<num;f++){
   auto t=abc+3*f; V e=t[1]-t[0],h=t[2]-t[0],v=cross(d,h);float det=dot(e,v);
   if(fabsf(det)<1e-9f)continue;
   V w=p-t[0];float s=dot(w,v)/det;if(s<0||s>1)continue;
   V u=cross(w,e);float r=dot(d,u)/det;if(r<0||r+s>1)continue;
   float dist=dot(h,u)/det;if(dist>1e-6f&&dist<dmin){dmin=dist;which[i]=gid;}
  }
  hit[i]=dmin;
 }
}
