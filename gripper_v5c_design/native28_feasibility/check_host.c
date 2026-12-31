#include <stdio.h>
#include <assert.h>
#include "sample28.h"
static int tests=0;
#define CHECK(v) do{++tests;assert(v);}while(0)
int main(void){
 /* All values below are test stimuli. No field calibration or GPIO is present. */
 Calibration28 c={2048,2048,2423,-2423,13213,50,8,63};
 uint32_t now=0x00000004u;
 Sample28 s={UINT32_MAX,now-7,now-5,now-3,now-1,2148,1948,1500,16383,SAMPLE_FLAGS};
 History28 h={0};Reading28 out={0};
 CHECK(sample28(&(Calibration28){0},&s,now,&h,&out)==OBS_INVALID&&!out.valid&&!h.seeded);
 CHECK(sample28(&c,&s,now,&h,&out)==OBS_OK&&out.valid&&!out.delta_valid);
 CHECK(out.ia_ua==242300&&out.ib_ua==242300&&out.vm_uv==19819500);
 ++s.index;s.angle14=0;
 CHECK(sample28(&c,&s,now,&h,&out)==OBS_OK&&out.delta_valid&&out.angle_delta==1);
 CHECK(sample28(&c,&s,now,&h,&out)==OBS_GAP&&!out.valid);
 ++s.index;s.angle14=16383;
 CHECK(sample28(&c,&s,now,&h,&out)==OBS_OK&&out.angle_delta==-1);
 ++s.index;
 for(unsigned i=0;i<15;i++){
  Sample28 t=s;t.flags=(uint8_t)i;
  CHECK(sample28(&c,&t,now,&h,&out)==OBS_INVALID&&!out.valid);
 }
 Sample28 bad=s;bad.angle14=16384;
 CHECK(sample28(&c,&bad,now,&h,&out)==OBS_INVALID&&!out.valid);
 bad=s;bad.t_angle_us=now+1;
 CHECK(sample28(&c,&bad,now,&h,&out)==OBS_TIME&&!out.valid);
 bad=s;bad.t_a_us=now-12;
 CHECK(sample28(&c,&bad,now,&h,&out)==OBS_TIME&&!out.valid);
 CHECK(sample28(&c,&s,now+60,&h,&out)==OBS_TIME&&!out.valid);
 bad=s;bad.index+=2;
 CHECK(sample28(&c,&bad,now,&h,&out)==OBS_GAP&&!out.valid);
 bad=s;bad.angle14=8191;
 CHECK(sample28(&c,&bad,now,&h,&out)==OBS_ANGLE&&!out.valid);
 CHECK(h.angle==16383&&h.index==1);
 for(int i=0;i<4096;i++){
  Sample28 t=s;t.adc_a=t.adc_b=t.adc_vm=(uint16_t)i;
  History28 scratch={0};int ok=sample28(&c,&t,now,&scratch,&out);
  if(i==0||i==4095){CHECK(ok==OBS_SATURATED&&!out.valid);continue;}
  CHECK(ok==OBS_OK&&out.ia_ua==(i-2048)*2423&&out.ib_ua==(2048-i)*2423&&out.vm_uv==(unsigned)i*13213u);
 }
 for(int i=0;i<16384;i++)for(int j=-1;j<=1;j+=2){
  History28 scratch={0,(uint16_t)i,1};Sample28 t=s;t.index=1;t.angle14=(uint16_t)((16384+i+j)%16384);
  CHECK(sample28(&c,&t,now,&scratch,&out)==OBS_OK&&out.angle_delta==j&&out.valid);
 }
 printf("%d pass\n",tests);
 return 0;
}
