#pragma once
#include <stdint.h>
// TS 36.211 7.2. Fixed 31-bit shift registers for cell-specific sequences.
struct Gold {
    uint32_t x,y;
    Gold(unsigned init,int skip=0):x(1),y(init){
        for(int i=0;i<1600+skip;i++)step();
    }
    int step(){
        int val=1-2*int((x^y)&1);
        x=(x>>1)|(((x^(x>>3))&1)<<30);
        y=(y>>1)|(((y^(y>>1)^(y>>2)^(y>>3))&1)<<30);
        return val;
    }
    template<class C> C pilot(){
        float a=step()*.70710678f;
        return C{a,-step()*.70710678f};
    }
};
