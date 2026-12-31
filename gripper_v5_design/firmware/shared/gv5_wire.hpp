#pragma once
// GV5 v1, classical CAN, fixed 8-byte standard data frames, little endian.
// This file is shared verbatim by the F103, F405 and host-only tests.
#include <stdint.h>
#include <stddef.h>
namespace gv5 {
constexpr uint16_t RX=0x3d0, S0=0x3d1;
constexpr uint8_t Tag=0xd5, Wire=0x51;
constexpr uint16_t Invalid=0xffff;
constexpr uint16_t SyncWindow=10, NewCmdAge=52, Lease=150;
enum class Op:uint8_t { None=0,Off=0x10,Prepare=0x21,Arm=0x32,Move=0x43,Clear=0x54,Keep=0x65,Query=0x76,LoadPrepare=0x87,LoadOn=0x98,LoadHold=0xa9 };
enum class State:uint8_t { Off, Prepared, Starting, On, Lockout };
enum class Fault:uint8_t { None, Sensor, SampleADC, RawSupply, DriverFault, NoPower, Overcurrent,
                           Expired, Travel, Stalled, Scheduler, Bus, Jumper, SupplyStuck, Measure };
enum Bits:uint8_t { EncoderOK=1,AnalogOK=2,Calibrated=4,RailOK=8,PowerCommand=16,
                    PWMActive=32,DriveBuild=64,NearTarget=128 };
struct Frame {uint16_t id=0;uint8_t data[8]={};};
inline uint16_t u16(const uint8_t* p){return uint16_t(p[0])|(uint16_t(p[1])<<8);}
inline void put(uint8_t* p,uint16_t v){p[0]=uint8_t(v);p[1]=uint8_t(v>>8);}
inline uint8_t crc8(const uint8_t* d, unsigned len=7){
 uint8_t c=0;for(unsigned i=0;i<len;++i){c^=d[i];for(unsigned k=0;k<8;k++)c=(c&128)?uint8_t((c<<1)^7):uint8_t(c<<1);}return c;
}
struct Cmd {
 Op op=Op::None;uint16_t ticket=0;uint16_t gap=0;uint8_t lim=0;
 // gap: 0.01 mm at the pads. lim: 10 mA per count.
 bool valid()const{
  if(op==Op::Off||op==Op::Query)return !ticket&&!gap&&!lim;
  if(!ticket)return false;
  if(op==Op::LoadPrepare||op==Op::LoadOn||op==Op::LoadHold)return gap==0x4c44&&lim==0xb1;
  if(op==Op::Clear||op==Op::Keep)return !gap&&!lim;
  if(op==Op::Prepare||op==Op::Arm||op==Op::Move)return gap<=6600 && lim>=10 && lim<=180;
  return false;
 }
 Frame encode()const{
  Frame f;f.id=RX;auto d=f.data;d[0]=Tag;d[1]=uint8_t(op);put(d+2,ticket);put(d+4,gap);d[6]=lim;d[7]=crc8(d);return f;
 }
 static bool parse(uint32_t id,bool ext,bool rtr,unsigned dlc,const uint8_t* d,Cmd& out){
  if(!d||id!=RX||ext||rtr||dlc!=8||d[0]!=Tag||d[7]!=crc8(d))return false;
  const Cmd c{Op(d[1]),u16(d+2),u16(d+4),d[6]};
  if(!c.valid())return false;
  out=c;return true;
 }
};
struct Sample {
 uint8_t seq=0,bits=0;
 State state=State::Off;Fault fault=Fault::None;
 Op ack=Op::None;
 uint16_t ticket=0,angle=Invalid,gap=Invalid;
 int16_t ma=0;
 uint16_t peak=0,rail=0,adc=Invalid,imon=0,raw=0,pwm=0;
 Frame part(unsigned n)const{
  Frame f; if(n>=4)return f;
  f.id=uint16_t(S0+n);auto d=f.data;d[0]=seq;d[1]=uint8_t(Wire+n);
  if(n==0){d[2]=bits;d[3]=uint8_t(fault);put(d+4,ticket);d[6]=uint8_t(state);d[7]=uint8_t(ack);}
  if(n==1){put(d+2,angle);put(d+4,gap);put(d+6,uint16_t(ma));}
  if(n==2){put(d+2,peak);put(d+4,rail);put(d+6,adc);}
  if(n==3){put(d+2,imon);put(d+4,raw);put(d+6,pwm);}
  return f;
 }
};
enum class Reply:uint8_t { Read=0,Queued=1,Rejected=2,Stale=3,Busy=4 };
struct Snapshot {
 uint8_t data[4][8]={};
 uint32_t at=0;bool valid=false;
 uint16_t age(uint32_t now)const{
  if(!valid)return Invalid;
  return now-at>=65534 ? 65534:uint16_t(now-at);
 }
 size_t pack(uint32_t now,Reply r,uint8_t* d,size_t cap)const{
  if(d==nullptr||cap<30)return 0;
  d[0]=Wire;d[1]=uint8_t(r);put(d+2,age(now));
  d[4]=data[0][0];d[5]=data[0][2];d[6]=data[0][3];
  d[7]=data[0][6];d[8]=data[0][4];d[9]=data[0][5];
  d[10]=data[0][7];d[11]=0;
  for(int i=1;i<4;i++)for(int j=0;j<6;j++)d[12+6*(i-1)+j]=data[i][2+j];
  return 30;
 }
};
struct Receive {
 Snapshot ready{},building{};
 uint8_t mask=0;
 void expire(uint32_t now){
  if(ready.valid && now-ready.at>1000)ready.valid=false;
  if(mask && now-building.at>SyncWindow)mask=0;
 }
 // Called in CAN RX context. Do not combine old frames across counter wrap.
 bool ingest(uint32_t now,uint32_t id,bool ext,bool rtr,unsigned dlc,const uint8_t* d){
  expire(now);
  if(!d||id<S0||id>=S0+4||ext||rtr||dlc!=8)return false;
  unsigned n=id-S0;
  if(d[1]!=Wire+n)return false;
  if(!n){
   if(d[6]>uint8_t(State::Lockout)||d[3]>uint8_t(Fault::Measure)||!u16(d+4))return false;
   if(ready.valid&&ready.data[0][0]==d[0]&&u16(d+4)==u16(ready.data[0]+4))return false;
   building.at=now;mask=0;
  }else if(!(mask&1)||d[0]!=building.data[0][0]||(mask&(1u<<n)))return false;
  for(int j=0;j<8;j++)building.data[n][j]=d[j];
  mask|=uint8_t(1u<<n);
  if(mask==15){
   mask=0;
   if(ready.valid && d[0]==ready.data[0][0] && u16(ready.data[0]+4)==u16(building.data[0]+4))return false;
   building.valid=true;ready=building;
  }
  return true;
 }
};
}
