#pragma once
// Dummy V2 + one MKS SERVO28D CAN. No intermediate MCU, supply PCB or serial layer.
// Protocol reference: Makerbase SERVOxxD CAN V1.0.9. All multi-byte MKS fields are big endian.
#include <stdint.h>
#include <stddef.h>
namespace bcan {
constexpr uint16_t Node=0x3F0, Group=0x3F1, Unknown=0xFFFF;
static_assert(Node>>7==7 && Node!=Group && Group>>7==7, "must not enter the six joint or broadcast ranges");
constexpr uint8_t Wire=0xb7;
constexpr uint32_t Turn=16384;
enum class Code:uint8_t {None=0,Angle=0x31,Speed=0x32,Power=0x38,Error=0x39,Enabled=0x3a,Stall=0x3e,
  Model=0x40,Mode=0x82,Current=0x83,Protect=0x88,Rate=0x8a,Response=0x8c,GroupId=0x8d,
  Watchdog=0x98,Deviation=0x9d,Status=0xf1,Enable=0xf3,Relative=0xf4};
inline uint8_t val(Code x){return static_cast<uint8_t>(x);}
inline uint16_t be(const uint8_t *p){return uint16_t((uint16_t(p[0])<<8)|p[1]);}
inline uint16_t le(const uint8_t *p){return uint16_t((uint16_t(p[1])<<8)|p[0]);}
inline void put(uint8_t *p,uint16_t x){p[0]=uint8_t(x);p[1]=uint8_t(x>>8);}
inline uint8_t sum(uint16_t id,const uint8_t* p,size_t n){
 uint32_t x=id;for(size_t j=0;j<n;++j)x+=p[j];return uint8_t(x);
}
inline int64_t sint(const uint8_t *p,int n){
 int64_t v=(*p&0x80)?-1:0;for(int i=0;i<n;i++)v=v*256+p[i];return v;
}
inline uint8_t check8(const uint8_t*p,unsigned n){
 uint8_t x=0;for(unsigned j=0;j<n;j++){x^=p[j];for(int k=0;k<8;k++)x=(x&128)?uint8_t(x<<1)^7:uint8_t(x<<1);}return x;
}
struct Frame{
 uint16_t id=Node;
 uint8_t dlc=0;
 uint8_t d[8]={};
};
inline bool param(Code c){
 switch(c){
 case Code::Mode:case Code::Current:case Code::Protect:case Code::Rate:
 case Code::Response:case Code::GroupId:case Code::Watchdog:case Code::Deviation:return true;
 default:return false;
 }
}
inline bool readable(Code c){
 switch(c){
 case Code::Angle:case Code::Speed:case Code::Power:case Code::Error:case Code::Enabled:
 case Code::Stall:case Code::Model:case Code::Status:return true;
 default:return param(c);
 }
}
inline Frame seal(Frame q){
 if(q.id!=Node||q.dlc<2||q.dlc>8)return {};
 q.d[q.dlc-1]=sum(q.id,q.d,q.dlc-1);return q;
}
inline Frame query(Code c){
 if(!readable(c))return {};
 Frame q;
 if(param(c)){q.dlc=3;q.d[0]=0;q.d[1]=val(c);}
 else{q.dlc=2;q.d[0]=val(c);}
 return seal(q);
}
inline Frame enable(bool yes){
 Frame f;f.dlc=3;f.d[0]=val(Code::Enable);f.d[1]=uint8_t(yes);return seal(f);
}
inline Frame stop(){
 Frame f;f.dlc=8;f.d[0]=val(Code::Relative);return seal(f);
}
inline Frame relative(int32_t count,uint16_t rpm,uint8_t ac){
 // One small relative instruction only. Never repeat an unacknowledged displacement.
 if(!count||count< -1024||count>1024||rpm==0||rpm>12||ac<1||ac>10)return {};
 Frame f;f.dlc=8;f.d[0]=val(Code::Relative);f.d[1]=uint8_t(rpm>>8);f.d[2]=uint8_t(rpm);f.d[3]=ac;
 auto v=uint32_t(count);f.d[4]=uint8_t(v>>16);f.d[5]=uint8_t(v>>8);f.d[6]=uint8_t(v);return seal(f);
}
inline bool valid(uint32_t id,bool ext,bool rtr,unsigned n,const uint8_t*d){
 return d&&id==Node&&!ext&&!rtr&&n>=2&&n<=8&&sum(Node,d,n-1)==d[n-1];
}
inline bool permitted(uint32_t id,bool ext,bool rtr,unsigned n,const uint8_t*d,bool write){
 if(!valid(id,ext,rtr,n,d))return false;
 const Code c=Code(d[0]);
 if(n==2&&readable(c)&&!param(c))return true;
 if(n==3&&!d[0]&&param(Code(d[1])))return true;
 if(!write)return false;
 if(n==3&&c==Code::Enable&&d[1]<=1)return true;
 if(n==8&&c==Code::Relative){
  const auto delta=sint(d+4,3);
  if(!be(d+1))return !delta&&!d[3];
  return be(d+1)<=12&&d[3]>=1&&d[3]<=10&&delta>=-1024&&delta<=1024&&delta;
 }
 return false;
}
struct Reply{
 Code code=Code::None;
 int32_t value=0,aux=0;
 uint16_t fmt=0;
};
inline bool parse(uint32_t id,bool ext,bool rtr,unsigned n,const uint8_t*d,Reply &out){
 if(!valid(id,ext,rtr,n,d))return false;
 Reply q;q.code=Code(d[0]);
 const uint8_t *p=d+1;
 switch(q.code){
 case Code::Angle:{
  if(n!=8)return false;
  int64_t v=sint(p,6);
  if(v< -2000000||v>2000000)return false;
  q.value=int32_t(v);q.aux=int32_t(uint32_t(v)&0x3fffu);break;
 }
 case Code::Speed:if(n!=4)return false;q.value=int32_t(sint(p,2));break;
 case Code::Error:if(n!=6)return false;q.value=int32_t(sint(p,4));break;
 case Code::Power:
  // The example trace on p.40 has 6 bytes including checksum, not the printed 5.
  if(n!=6)return false;
  q.value=be(p);q.aux=be(p+2);if(q.value==0||q.value==65535||q.aux==65535)return false;
  break;
 case Code::Model:{
  // V1.0.9 p.38 has inconsistent columns. Preserve all reported FW octets and
  // demand an exact bench fingerprint for write authorization, never accept DLC=5.
  if((n!=6&&n!=7)||p[0]>>4>1)return false;
  q.value=p[0];q.aux=0;
  for(unsigned j=2;j<n-2;j++)q.aux=q.aux*256+d[j];
  q.fmt=uint16_t(n<<8)|d[n-2];break;
 }
 case Code::Enabled:case Code::Stall:case Code::Protect:
  if(n!=3||p[0]>1)return false;
  q.value=p[0];break;
 case Code::Mode:case Code::Rate:case Code::Status:case Code::Enable:case Code::Relative:
  if(n!=3||p[0]>6)return false;
  q.value=p[0];break;
 case Code::Response:case Code::Current:case Code::GroupId:
  if(n!=4||be(p)==0xffff)return false;
  q.value=be(p);break;
 case Code::Watchdog:{
  if(n!=6)return false;
  uint32_t v=(uint32_t(be(p))<<16)|be(p+2);if(v>60000000)return false;q.value=int32_t(v);break;
 }
 case Code::Deviation:
  if(n!=7||p[0]>1)return false;
  q.value=p[0];q.aux=be(p+1);q.fmt=be(p+3);break;
 default:return false;
 }
 out=q;return true;
}
} // namespace
