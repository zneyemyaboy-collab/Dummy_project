#include "monitor.hpp"
#include <cstdio>
#include <initializer_list>
#include <cmath>
#include <cstdlib>
#include <limits>
using namespace isolation;
int count=0;
#define REQUIRE(x) do{if(!(x)){std::fprintf(stderr,"field monitor check fails at %d\n",__LINE__);return 2;}++count;}while(false)
int main(){
    for(uint32_t base:{0u,4294967210u}){
        { Monitor g;
          REQUIRE(!g.begin(base,true) && g.latched==Fault::UnknownBaseline); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(!g.begin(base,false) && g.latched==Fault::UnknownBaseline); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));
          REQUIRE(g.observeReference(base+499,0,.002f,.5f));
          g.checkTime(base+998); REQUIRE(g.valid());
          g.checkTime(base+999); REQUIRE(!g.valid() && g.latched==Fault::Deadline);
          REQUIRE(!g.observeReference(base+1000,0,.002f,.5f)); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));
          REQUIRE(!g.observeReference(base+500,0,.002f,.5f));
          REQUIRE(!g.observeReference(base+501,0,.002f,.5f)); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));
          REQUIRE(!g.begin(base+1,true) && g.latched==Fault::DuplicateEnable);
          REQUIRE(!g.observeReference(base+2,0,.002f,.5f)); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(!g.observeReference(base,0,.002f,.5f));
          REQUIRE(!g.begin(base+1,true)); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));
          g.checkTime(base-1); REQUIRE(g.latched==Fault::OutOfOrder); }
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));g.permitInFixture=false;
          REQUIRE(!g.observeReference(base+99,0,.1f,.5f));}
        { Monitor g;g.permitInFixture=true;
          REQUIRE(g.begin(base,true));g.close();
          REQUIRE(!g.begin(base+1,true));}
        for(uint32_t offset=0;offset<1000;offset++){
            Monitor g; g.permitInFixture=true;
            REQUIRE(g.begin(base,true));
            REQUIRE(g.observeReference(base+100,0,.1f,.1f));
            g.close();REQUIRE(!g.valid());
            REQUIRE(!g.observeReference(base+100+offset,0,.1f,.1f));
            REQUIRE(!g.begin(base+100+offset,true));
        }
        for(float bad:{std::numeric_limits<float>::quiet_NaN(),std::numeric_limits<float>::infinity(),-std::numeric_limits<float>::infinity()}){
            Monitor g;g.permitInFixture=true;
            REQUIRE(g.begin(base,true));REQUIRE(!g.observeReference(base+50,bad,.2f,.3f));}
        for(float bad:{-1.f,0.f,.51f,1.f/999999.f}){
            Monitor g;g.permitInFixture=true;REQUIRE(g.begin(base,true));
            REQUIRE(!g.observeReference(base+1,0,bad,.5f));}
    }
    std::printf("PASS: %d checks, including 2000 post-stop offsets, deadlines and rollover\n",count);
}
