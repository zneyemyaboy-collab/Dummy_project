#ifndef SAMPLE28_H
#define SAMPLE28_H
/* Original observation-only math. It cannot configure, enable or drive a peripheral. */
#include <stdint.h>
enum { WINDOW_A=1, WINDOW_B=2, VM_VALID=4, ANGLE_VALID=8, SAMPLE_FLAGS=15 };
enum { OBS_OK, OBS_INVALID, OBS_TIME, OBS_SATURATED, OBS_GAP, OBS_ANGLE };
typedef struct {
    int32_t zero_a,zero_b;             /* measured ADC offset in counts */
    int32_t ua_per_tick_a,ua_per_tick_b; /* signed, calibrated independently */
    uint32_t uv_per_tick_vm,max_age_us,max_skew_us;
    uint16_t max_increment;
} Calibration28;
typedef struct {
    uint32_t index,t_a_us,t_b_us,t_vm_us,t_angle_us;
    uint16_t adc_a,adc_b,adc_vm,angle14;
    uint8_t flags; /* caller must prove valid bridge windows and encoder status/parity */
} Sample28;
typedef struct { uint32_t index;uint16_t angle;uint8_t seeded; } History28;
typedef struct {
    int32_t ia_ua,ib_ua;
    uint32_t vm_uv;
    int32_t angle_delta;
    uint16_t angle;
    uint8_t valid,delta_valid;
} Reading28;
int sample28(const Calibration28*,const Sample28*,uint32_t,History28*,Reading28*);
#endif
