// Generate vectors locally from specified units. No downloaded code is executed.
#include "bcan_wire.hpp"
#include <cstdint>
#include <cstdio>
#include <cassert>
#include <initializer_list>
using namespace bcan;
int main(){
 int npos=0,ncur=0;
 for(int i=-2000000;i<=2000000;i+=131){
  Frame f;f.d[0]=0x31;f.dlc=8;
  for(int j=0;j<6;++j)f.d[j+1]=uint8_t(uint64_t(int64_t(i))>>(40-j*8));
  f=seal(f);Reply r;
  assert(parse(Node,false,false,f.dlc,f.d,r)&&r.value==i&&r.aux==(i&16383));++npos;
 }
 for(int i=0;i<65536;i++){
  Frame f;f.d[0]=0x38;f.d[1]=0x5d;f.d[2]=0xc0;f.d[3]=uint8_t(i>>8);f.d[4]=uint8_t(i);f.dlc=6;
  f=seal(f);Reply r;
  const bool ok=parse(Node,false,false,f.dlc,f.d,r);
  assert(ok==(i!=65535));
  if(ok){assert(r.value==24000&&r.aux==i);++ncur;}
 }
 // One ideal revolution, a reverse step, and two cross-check samples.
 for(int i:{16384,-16,32752,8192}){
  Frame f;f.d[0]=0x31;f.dlc=8;
  for(int j=0;j<6;++j)f.d[j+1]=uint8_t(uint64_t(int64_t(i))>>(40-j*8));
  f=seal(f);Reply r;
  assert(parse(Node,false,false,f.dlc,f.d,r)&&r.value==i);
  std::printf("%d,%d,%d\n",i,r.value,int(sint(f.d+1,4)));
 }
 assert(query(Code::Angle).d[1]==0x21&&query(Code::Power).d[1]==0x28);
 for(unsigned k=0;k<=2047;k++){
  unsigned char p[5]={0x38,0x5D,0xC0,1,0xF4};
  assert(sum(k,p,5)==uint8_t((k+0x38+0x5d+0xc0+1+0xf4)&255));
 }
 std::printf("checked %d in-range encoder values, %d valid currents, 1 sentinel, 2048 ID sums\n",npos,ncur);
}
