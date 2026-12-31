// Small 45-degree router for short board traces. Cost units are 0.01 mm.
#include <vector>
#include <cmath>
#include <cstdint>
#include <queue>
#include <algorithm>
#include <limits>
#include <cstdlib>
struct Entry { int f,dist,node; bool operator<(const Entry& s)const {
 if(f!=s.f)return f>s.f;
 if(dist!=s.dist)return dist<s.dist;
 return node>s.node;
}};
#if defined(_WIN32)
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C"
#endif
// Returned path runs from first node in src to one member of target.
// mask layers [top,bottom,via,target_top,target_bottom] uint8.
API int walkgrid(int nx,int ny, const uint8_t* mask,const int*src,int n,
                 int plane,int forbid_via,int scale,int* out,int cap, const int* costs){
 const int slab=nx*ny;
 const int dx[8]={1,1,0,-1,-1,-1,0,1};
 const int dy[8]={0,1,1,1,0,-1,-1,-1};
 const int step[8]={1,1+nx,nx,nx-1,-1,-1-nx,-nx,1-nx};
 const uint8_t* goal=mask+3*slab;
 const int via=forbid_via?100000:460;
 int left=nx,rt=0,up=ny,bot=0;
 bool tops=false,bots=false;
 if(!plane)for(int i=0;i<2*slab;i++)if(goal[i]){
   int x=i%nx,y=(i%slab)/nx;
   left=std::min(x,left);rt=std::max(x,rt);up=std::min(y,up);bot=std::max(y,bot);
   if(i<slab)tops=true;else bots=true;
 }
 auto score=[&](int j){
   if(plane)return 0;
   int x=j%nx,y=(j%slab)/nx;
   int a=std::max(0,std::max(left-x,x-rt)),b=std::max(0,std::max(up-y,y-bot));
   return scale*std::max(a,b)+(scale*4/10)*std::min(a,b)+
    ((j<slab&&!tops)||(j>=slab&&!bots)?via:0);
 };
 std::vector<int> dist(slab*2,1000000000),back(slab*2,-1);
 std::priority_queue<Entry> q;
 for(int i=0;i<n;i++){
   int j=src[i];if(mask[j])continue;
   dist[j]=0;q.push({score(j),0,j});
 }
 int dest=-1;
 while(!q.empty()){
  Entry e=q.top();q.pop();int j=e.node,old=e.dist;
  if(dist[j]!=old)continue;
  int r=j%slab;
  if(goal[j]||(plane && !mask[2*slab+r])){dest=j;break;}
  int x=r%nx,y=r/nx,diff=back[j]<0?0:j-back[j];
  for(int dir=0;dir<8;dir++){
   if(x+dx[dir]<0||x+dx[dir]>=nx||y+dy[dir]<0||y+dy[dir]>=ny) continue;
   int to=j+step[dir]; if(mask[to])continue;
   if((dir&1)&&mask[j+dx[dir]]&&mask[j+dy[dir]*nx])continue;
   int bend=diff&&diff!=step[dir]&&std::abs(diff)!=slab?38:0;
   int nd=old+((dir&1)?scale*14/10:scale)+bend+(costs?costs[to]:0);
   if(nd>=dist[to]) continue;
   dist[to]=nd;back[to]=j;q.push({nd+score(to),nd,to});
  }
  if(!plane&&!forbid_via&&!mask[2*slab+r]){
    int to=j>=slab?r:j+slab;int nd=old+via+(costs?costs[2*slab+r]*8+costs[to]:0);
    if(nd<dist[to]&&!mask[to]){
     dist[to]=nd;back[to]=j;q.push({nd+score(to),nd,to});
    }
  }
 }
 if(dest<0)return 0;
 int ct=0;
 for(int j=dest;j!=-1;j=back[j]){if(ct>=cap)return -1;out[ct++]=j;}
 std::reverse(out,out+ct);return ct;
}
