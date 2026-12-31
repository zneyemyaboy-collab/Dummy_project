// Host-only harness: deterministic synthetic samples sent via the exact firmware wire code.
#include "gv5_control.hpp"
#include <cstdio>
#include <cstring>
int main(){
 using namespace gv5;
 unsigned char data[8];unsigned val;
 while(std::scanf("%2x",&val)==1){
  data[0]=uint8_t(val);
  for(int j=1;j<8;++j){if(std::scanf("%2x",&val)!=1)return 3;data[j]=uint8_t(val);}
  Cmd cmd;
  if(!Cmd::parse(RX,false,false,8,data,cmd)){std::puts("invalid");continue;}
  Sample s;s.seq=43;s.state=State::Off;s.bits=EncoderOK|AnalogOK|Calibrated|DriveBuild;
  s.ack=cmd.op;s.ticket=12345;s.angle=8192;s.gap=3300;s.ma=-220;s.peak=651;s.rail=5998;s.adc=1911;s.imon=36;s.raw=6001;
  Receive r;
  for(int i=0;i<4;i++){
   auto p=s.part(i);
   if(!r.ingest(120+i,p.id,false,false,8,p.data))return 4;
  }
  uint8_t out[30];
  if(r.ready.pack(125,Reply::Queued,out,30)!=30)return 5;
  for(uint8_t b:out)std::printf("%02x",unsigned(b));
  std::puts("");
 }
}
