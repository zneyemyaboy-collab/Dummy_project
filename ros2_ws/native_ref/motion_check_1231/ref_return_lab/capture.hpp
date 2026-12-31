// Native-test-only observer. Emits a stream of inputs + the reference trace
// for independent instruction replay. No control or device calls.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include "instances/return_shadow.hpp"
namespace ref_capture {
static_assert(sizeof(ref_lab::Sample)==168 && sizeof(ref_lab::Trace)==88,"unexpected data model");
static_assert(offsetof(ref_lab::Trace,reference)==40 && offsetof(ref_lab::Trace,phase)==32,"trace layout");
static_assert(offsetof(ref_lab::Sample,measured)==84 && offsetof(ref_lab::Sample,finished)==162,"input layout");
static FILE* file=nullptr;
void writeEvent(uint8_t op,const ref_lab::Sample& sample){
    if(!file){
        file=std::fopen("model_events.bin","wb");
        if(!file)std::abort();
    }
    unsigned char data[257]{};
    data[0]=op;
    const auto* from=reinterpret_cast<const unsigned char*>(&sample);
    for(size_t i=0;i<166;i++)data[i+1]=from[i];
    const auto* trace=reinterpret_cast<const volatile unsigned char*>(&ref_lab::shadowTrace);
    for(size_t i=0;i<88;i++)data[169+i]=trace[i];
    if(std::fwrite(data,1,sizeof(data),file)!=sizeof(data))std::abort();
}
void beginCase(){
    auto* trace=reinterpret_cast<volatile unsigned char*>(&ref_lab::shadowTrace);
    for(size_t i=0;i<88;i++)trace[i]=0;
    writeEvent(255,{});
}
class Event {
    uint8_t kind;
    ref_lab::Sample sample;
public:
    explicit Event(uint8_t k):kind(k),sample{}{}
    Event(uint8_t k,uint32_t t):kind(k),sample{}{sample.now=t;}
    Event(uint8_t k, const ref_lab::Sample& s):kind(k),sample(s){}
    ~Event(){writeEvent(kind,sample);}
};
}
