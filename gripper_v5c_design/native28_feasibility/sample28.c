#include "sample28.h"
/* No guessed scale, zero, time budget or encoder speed limit is accepted by default. */
static int scale_ok(int32_t v){return v!=0&&v>=-100000&&v<=100000;}
int sample28(const Calibration28* c,const Sample28* s,uint32_t now,History28* h,Reading28* out){
    if(!out)return OBS_INVALID;
    *out=(Reading28){0};
    if(!h||!s||!c||s->flags!=SAMPLE_FLAGS||s->angle14>=16384||
       !scale_ok(c->ua_per_tick_a)||!scale_ok(c->ua_per_tick_b)||
       c->zero_a<1||c->zero_a>4094||c->zero_b<1||c->zero_b>4094||
       c->uv_per_tick_vm==0||c->uv_per_tick_vm>100000||
       !c->max_age_us||c->max_age_us>=0x80000000u||c->max_skew_us>c->max_age_us||
       !c->max_increment||c->max_increment>=8192)return OBS_INVALID;
    const uint32_t age[]={now-s->t_a_us,now-s->t_b_us,now-s->t_vm_us,now-s->t_angle_us};
    uint32_t oldest=age[0],youngest=age[0];
    for(unsigned i=1;i<4;++i){
        if(age[i]>oldest)oldest=age[i];
        if(age[i]<youngest)youngest=age[i];
    }
    if(oldest>c->max_age_us||oldest-youngest>c->max_skew_us)return OBS_TIME;
    if(!s->adc_a||s->adc_a>=4095||!s->adc_b||s->adc_b>=4095||!s->adc_vm||s->adc_vm>=4095)
        return OBS_SATURATED;
    int32_t delta=0;
    if(h->seeded){
        if((uint32_t)(s->index-h->index)!=1u)return OBS_GAP;
        delta=(int32_t)s->angle14-h->angle;
        if(delta>8191)delta-=16384;
        if(delta< -8192)delta+=16384;
        if(delta>c->max_increment||delta<-(int32_t)c->max_increment)return OBS_ANGLE;
    }
    out->ia_ua=((int32_t)s->adc_a-c->zero_a)*c->ua_per_tick_a;
    out->ib_ua=((int32_t)s->adc_b-c->zero_b)*c->ua_per_tick_b;
    out->vm_uv=(uint32_t)s->adc_vm*c->uv_per_tick_vm;
    out->angle=s->angle14;out->angle_delta=delta;out->valid=1;out->delta_valid=h->seeded;
    *h=(History28){s->index,s->angle14,1};
    return OBS_OK;
}
