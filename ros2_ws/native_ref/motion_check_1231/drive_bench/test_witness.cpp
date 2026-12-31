// Pure additional-veto checks, no CAN object or firmware entry points.
#include "motion_witness.hpp"
#include <cstdio>
#include <cmath>
#include <limits>
#include <algorithm>
#include <random>

using namespace ref_lab;
static int checks=0;
#define CHECK(x) do{ if(!(x)) {std::fprintf(stderr,"line %d: %s\n",__LINE__,#x);return 1;}++checks;}while(false)
int main(){
    std::mt19937 random(76029);
    for(int axis=0;axis<6;++axis){
        const float step=360.f/(16384.f*ratio[axis]);
        for(float side:{-1.f,1.f}){
            float first[6],last[6];
            std::copy_n(rest,6,first);
            std::copy_n(rest,6,last);
            CHECK(progressObserved(first,last));
            first[axis]=rest[axis]+side*step*2.5f;
            last[axis]=first[axis];
            // Too small for this extra veto. It is never proof that motion occurred.
            CHECK(progressObserved(first,last));
            first[axis]=rest[axis]+side*step*4;
            last[axis]=first[axis];
            CHECK(!progressObserved(first,last));
            last[axis]=first[axis]-side*step;
            CHECK(!progressObserved(first,last));
            last[axis]=first[axis]+side*step;
            CHECK(!progressObserved(first,last));
            last[axis]=rest[axis];
            CHECK(progressObserved(first,last));
            first[axis]=rest[axis]+side*step*10;
            last[axis]=rest[axis]-side*step*8;
            CHECK(!progressObserved(first,last));
            first[axis]=std::numeric_limits<float>::infinity();
            CHECK(!progressObserved(first,last));
            first[axis]=rest[axis];
            last[axis]=std::numeric_limits<float>::quiet_NaN();
            CHECK(!progressObserved(first,last));
            for(int k=0;k<1000;k++){
                float d=step*std::uniform_real_distribution<float>(3.3f,18.f)(random);
                first[axis]=rest[axis]+side*d;
                last[axis]=first[axis];
                CHECK(!progressObserved(first,last));
                last[axis]=rest[axis]+side*.1f*d;
                CHECK(progressObserved(first,last));
                last[axis]=rest[axis]+side*.9f*d;
                CHECK(!progressObserved(first,last));
            }
        }
    }
    const float before[6]={-.0006f,-77.8481f,182.6869f,.0325f,.0338f,.1898f};
    const float justFlag[6]={0,-74.9944f,179.9996f,0,-.0004f,.1688f};
    const float final[6]={0,-75,180,0,0,.0984f};
    CHECK(!progressObserved(before,justFlag));
    CHECK(progressObserved(before,final));
    std::printf("PASS %d checks, all six axes, 14-bit nominal resolution, previous logged endpoints\n",checks);
}
