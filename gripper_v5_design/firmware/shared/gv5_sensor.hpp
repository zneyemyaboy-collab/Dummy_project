#pragma once
#include "gv5_wire.hpp"
namespace gv5 {
constexpr unsigned NCal=7;
struct Knot {uint16_t gap,angle,pulse;}; // 0.01 mm, encoder ticks, us
inline int delta(uint16_t a,uint16_t b){
 return ((int(a)-int(b)+24576)%16384)-8192;
}
inline bool mt6816(uint16_t word,uint16_t& raw){
 // Pair of low bytes from SPI address 3,4. Reject even-parity bad samples,
 // weak-field warning, and electrically stuck-all-low/high replies.
 if(word==0||word==0xffff||(word&2))return false;
 unsigned x=word;x^=x>>8;x^=x>>4;x^=x>>2;x^=x>>1;
 if(x&1)return false;
 raw=word>>2;return true;
}
inline int mag(int x){return x<0?-x:x;}
inline int rounddiv(int x,int d){return x>=0?(x+d/2)/d:-((-x+d/2)/d);}
struct Calibration {
 bool commissioned=false;
 uint16_t zero=2048; // ADC zero-current reference. Must be measured before commissioning.
 uint16_t vref=3300; // board measured VDDA in mV
 uint16_t gain=621; // calibrated ADC counts per ampere
 uint16_t maMax=1200;
 Knot points[NCal]={};
 bool currentValid()const{
  return zero>=1800&&zero<=2300&&vref>=3100&&vref<=3500&&gain>=550&&gain<=710;
 }
 bool valid()const{
  if(!commissioned||!currentValid()||maMax<100||maMax>1800)return false;
  const auto first=points[0],last=points[NCal-1];
  if(first.gap>600||last.gap>6600||last.gap<6000)return false;
  const int dir=delta(last.angle,first.angle)>0?1:-1;
  const int slope=last.pulse>first.pulse?1:-1;
  if(mag(delta(last.angle,first.angle))>5750||mag(delta(last.angle,first.angle))<3800)return false;
  for(unsigned i=0;i<NCal;i++){
   auto p=points[i];if(p.pulse<500||p.pulse>2500||p.angle>=16384)return false;
   // Place the magnetic 0/360 index outside the stroke. Then 0x0000 means failure.
   if(p.angle<256||p.angle>16127)return false;
   if(i){
    auto prev=points[i-1];int dg=int(p.gap)-prev.gap;
    int dp=(int(p.pulse)-prev.pulse)*slope;
    int da=(int(p.angle)-prev.angle)*dir;
    if(dg<250||dg>1600||dp<25||dp>650||da<130||da>1780||
       100*da<48*dg||100*da>129*dg)return false;
   }
  }
  return true;
 }
 uint16_t pulse(uint16_t gap)const{
  if(!valid()||gap<points[0].gap||gap>points[NCal-1].gap)return 0;
  for(unsigned k=1;k<NCal;k++){
   auto p=points[k-1],q=points[k];
   if(gap<=q.gap)return uint16_t(int(p.pulse)+rounddiv((int(q.pulse)-p.pulse)*(gap-p.gap),q.gap-p.gap));
  }
  return 0;
 }
 uint16_t gap(uint16_t angle)const{
  if(!valid()||angle>=16384)return Invalid;
  const int sign=points[0].angle<points[NCal-1].angle?1:-1;
  if((int(angle)-points[0].angle)*sign < -45 || (int(angle)-points[NCal-1].angle)*sign>45)return Invalid;
  if((int(angle)-points[0].angle)*sign<=0)return points[0].gap;
  for(unsigned k=1;k<NCal;k++){
   auto p=points[k-1],q=points[k];
   if((int(angle)-q.angle)*sign<=0)return uint16_t(int(p.gap)+rounddiv((int(angle)-p.angle)*sign*(q.gap-p.gap),(int(q.angle)-p.angle)*sign));
  }
  return points[NCal-1].gap;
 }
};
struct Inputs {
 uint16_t angle=Invalid,adc=0,peak=0,imon=0,raw=0,rail=0;
 int16_t ma=0;
 bool enc=false,analog=false,pg=false,flt=false,permit=false,bus=true;
};
struct ADCBlock {
 uint16_t values[8][4]{}; // PA0 IMON, PA1 RAW6, PA2 switched 6V, PA3 INA240
 void read(Inputs& in,const Calibration& cal)const{
  in.analog=cal.currentValid();if(!in.analog)return;
  uint32_t s[4]{};int maxAbs=0;
  for(unsigned i=0;i<8;i++){
   for(int k=0;k<4;k++){
    s[k]+=values[i][k];if(values[i][k]>4095)in.analog=false;
   }
   if(values[i][3]<45||values[i][3]>4050)in.analog=false;
   int dif=mag(int(values[i][3])-cal.zero);if(dif>maxAbs)maxAbs=dif;
  }
  in.adc=uint16_t((s[3]+4)/8);
  in.ma=int16_t(rounddiv((int(s[3])-cal.zero*8)*1000,cal.gain*8));
  in.peak=uint16_t(rounddiv(maxAbs*1000,cal.gain));
  // IMON lower leg 16.9k * 27.9uA/A = 471.51 mV/A. Do not use as a force reading.
  in.imon=uint16_t((uint64_t(s[0])*cal.vref*100000+4095ull*4*47151)/(4095ull*8*47151));
  in.raw=uint16_t((uint64_t(s[1])*cal.vref*92+4095u*40)/(4095u*80));
  in.rail=uint16_t((uint64_t(s[2])*cal.vref*92+4095u*40)/(4095u*80));
 }
};
struct Window {
 int sum=0;uint32_t adc=0,imon=0,rail=0,raw=0;
 uint16_t peak=0;uint8_t n=0;bool valid=true;
 void push(const Inputs& in){
  if(n>=20)return;
  ++n;sum+=in.ma;adc+=in.adc;imon+=in.imon;rail+=in.rail;raw+=in.raw;
  if(in.peak>peak)peak=in.peak;
  valid=valid&&in.analog;
 }
 void take(Sample& s){
  if(valid&&n==20){
   s.bits|=AnalogOK;
   s.ma=int16_t(rounddiv(sum,20));s.adc=(adc+10)/20;s.peak=peak;
   s.imon=(imon+10)/20;s.rail=(rail+10)/20;s.raw=(raw+10)/20;
  }
  *this=Window{};
 }
};
}
