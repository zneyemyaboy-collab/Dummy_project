#pragma once
// S62: exactly one actuator on each private branch. No broadcast or EEPROM writes.
#include "gv5_wire.hpp"
namespace s62 {
using namespace gv5;
enum class Type:uint8_t { Servo9=1, Step15=2 };
enum class Request:uint8_t { Identity, Setup, Ready, Position, Hold, Rate, Enable, Move, Disable, None };
struct Packet{uint8_t bytes[72]={};unsigned size=0;};
inline unsigned magnitude(int a){return a<0?unsigned(-a):unsigned(a);}
inline uint16_t crc16(const uint8_t *d,unsigned n){
 uint16_t r=0;
 while(n--){r^=uint16_t(*d++)<<8;for(int k=0;k<8;k++)r=(r&0x8000)?uint16_t((r<<1)^0x8005):uint16_t(r<<1);}
 return r;
}
inline uint8_t sum8(const uint8_t *d,unsigned n){unsigned v=0;while(n--)v+=*d++;return uint8_t(v);}
inline Packet dxl(uint8_t op,const uint8_t *arg,unsigned count) {
 Packet q{};if(count>42||(!arg&&count))return q;
 auto a=q.bytes;
 a[0]=a[1]=255;a[2]=253;a[3]=0;a[4]=1;
 unsigned n=7;
 for(unsigned i=0;i<=count;i++){
  a[n++]=i?arg[i-1]:op;
  if(n>=10&&a[n-3]==255&&a[n-2]==255&&a[n-1]==253)a[n++]=253;
 }
 put(a+5,uint16_t(n-5));put(a+n,crc16(a,n));q.size=n+2;return q;
}
inline Packet dxRead(uint16_t addr,uint16_t count){
 uint8_t a[4];put(a,addr);put(a+2,count);return dxl(2,a,4);
}
inline Packet dxWrite(uint16_t addr,uint32_t v,unsigned w){
 if(!w||w>4)return {};
 uint8_t a[6];put(a,addr);
 for(unsigned j=0;j<w;j++)a[2+j]=uint8_t(v>>(j*8));
 return dxl(3,a,w+2);
}
inline Packet mks(uint8_t op,const uint8_t *arg=nullptr,unsigned count=0){
 Packet q;if(count>7||(!arg&&count))return q;
 auto a=q.bytes;a[0]=0xfa;a[1]=1;a[2]=op;
 for(unsigned j=0;j<count;j++)a[3+j]=arg[j];
 a[3+count]=sum8(a,3+count);q.size=count+4;return q;
}
inline Packet absMove(int32_t absaxis,uint16_t rpm,uint8_t ac){
 if(!rpm||rpm>3000||!ac)return {};
 auto v=uint32_t(absaxis);
 uint8_t a[7]={uint8_t(rpm>>8),uint8_t(rpm),ac,uint8_t(v>>24),uint8_t(v>>16),uint8_t(v>>8),uint8_t(v)};
 return mks(0xf5,a,7);
}
struct Axis{
 int32_t count=0;
 uint16_t raw=Invalid;
 int16_t motor_ma=0;
 bool updated=false;
};
inline Packet request(Type k,Request r,const Axis& ax,uint16_t target,uint16_t limit){
 if(k==Type::Step15){
  uint8_t v=0;
  switch(r){
  case Request::Identity:return mks(0x40);
  case Request::Setup:return mks(0x3a);
  case Request::Ready:return mks(0x3a);
  case Request::Position:return mks(0x31);
  case Request::Move:{
   if(target>=16384||ax.raw>=16384||ax.count>1000000||ax.count< -1000000)return {};
   return absMove(ax.count+int(target)-ax.raw,12,2);
  }
  case Request::Enable:v=1;return mks(0xf3,&v,1);
  case Request::Hold:case Request::Disable:return mks(0xf3,&v,1);
  default:return {};
  }
 }
 if(k!=Type::Servo9)return {};
 switch(r){
 case Request::Identity:return dxRead(0,12);
 case Request::Setup:return dxRead(64,7);
 case Request::Ready:return dxRead(64,7);
 case Request::Position:return dxRead(126,21);
 case Request::Hold:{
  if(ax.raw>=4096||!limit||limit>220)return {};
  // Mode 5, limited set point and RAM profile are required before enabling.
  return dxWrite(102,limit,2);
 }
 case Request::Rate:{
  const uint8_t data[10]={108,0,6,0,0,0,9,0,0,0};
  return dxl(3,data,10);
 }
 case Request::Move:if(target<4096)return dxWrite(116,target,4);return {};
 case Request::Enable:return dxWrite(64,1,1);
 case Request::Disable:return dxWrite(64,0,1);
 default:return {};
 }
}
inline bool decodeServo(Request r,const uint8_t *a,unsigned n,Axis& ax){
 if(!a||n<11||n>72||a[0]!=255||a[1]!=255||a[2]!=253||a[3]||a[4]!=1||
    uint32_t(u16(a+5))+7u!=n||a[7]!=0x55||a[8]||crc16(a,n-2)!=u16(a+n-2))return false;
 uint8_t data[64];unsigned len=0;
 for(unsigned i=9;i<n-2;i++){
  data[len++]=a[i];
  if(len>=3&&data[len-3]==255&&data[len-2]==255&&data[len-1]==253){
   if(i+1>=n-2||a[i+1]!=253)return false;
   ++i;
  }
 }
 switch(r){
 case Request::Identity:return len==12&&u16(data)==1220&&data[7]==1&&data[8]==1&&data[10]==0&&data[11]==5;
 case Request::Setup:return len==7&&!data[0]&&data[4]==2&&!data[6];
 case Request::Ready:return len==7&&data[0]==1&&data[4]==2&&!data[6];
 case Request::Position:
  if(len!=21||data[8]||data[9]||u16(data+6)>=4096||u16(data+18)<74||u16(data+18)>110||data[20]>=65)return false;
  ax.raw=u16(data+6);ax.count=ax.raw;ax.motor_ma=int16_t(u16(data));ax.updated=true;return true;
 case Request::Move:case Request::Rate:case Request::Hold:case Request::Enable:case Request::Disable:return !len;
 default:return false;
 }
}
inline bool decodeStep(Request r,const uint8_t *a,unsigned n,Axis& ax){
 if(!a||n<5||n>11||a[0]!=0xfb||a[1]!=1||sum8(a,n-1)!=a[n-1])return false;
 switch(r){
 case Request::Identity:return n==9&&a[2]==0x40&&a[3]==0x15;
 case Request::Setup:return n==5&&a[2]==0x3a&&a[3]==0;
 case Request::Ready:return n==5&&a[2]==0x3a&&a[3]==1;
 case Request::Position:{
  if(n!=10||a[2]!=0x31)return false;
  int64_t v=(a[3]&0x80)?-1:0;
  for(unsigned j=3;j<9;j++)v=v*256+a[j];
  if(v>1000000||v< -1000000)return false;
  ax.count=int32_t(v);ax.raw=uint16_t(uint32_t(v)&0x3fff);ax.updated=true;return true;
 }
 case Request::Enable:case Request::Hold:case Request::Disable:return n==5&&a[2]==0xf3&&a[3]==1;
 case Request::Move:return n==5&&a[2]==0xf5&&(a[3]==1||a[3]==2);
 default:return false;
 }
}
inline bool parse(Type k,Request r,const Packet& q,Axis& ax){
 return k==Type::Servo9?decodeServo(r,q.bytes,q.size,ax):(k==Type::Step15&&decodeStep(r,q.bytes,q.size,ax));
}
}
