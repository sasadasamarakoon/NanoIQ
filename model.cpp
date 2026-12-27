// Numerical comparison of the USB test vector with a Gaussian FSK model.
// Does not configure RADIO, generate a packet, or drive any pin.
#include "model.h"
#include "baseband.h"
#include <math.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O3")
#endif
namespace model {
using nanoiq::C;
#include "model_refs.h"
constexpr int symbols=length/8;
static C rotate(C a,int q){
    switch(q&3){
        case 0:return a;
        case 1:return {-a.y,a.x};
        case 2:return {-a.x,-a.y};
        default:return {a.y,-a.x};
    }
}
// 16 MS/s model grid. The 800 us body begins at symbol 208.
// Last 103.125 us of the previous period form the cyclic prefix.
static C target(const uint32_t *v,int t){
    int pos=(t+(1600-208)*8)*3;
    int n=pos/25-7;
    const float *w=interp[pos%25];
    if(n>=1536)n-=1536;
    C z={};
    for(int j=0;j<16;j++){
        uint32_t a=v[198+n];
        z.x+=int16_t(a)*w[j];
        z.y+=int16_t(a>>16)*w[j];
        if(++n==1536)n=0;
    }
    return z;
}
void compare(uint32_t *v){
    // Four phase quadrants plus previous and current signs. A state has
    // exactly two predecessors. Store one decision bit per state and time.
    // Previous best is retained in the high 16 bits of each scratch word.
    uint32_t *path=v+length;
    for(int i=0;i<symbols;i++)path[i]=0;
    float best=-1.e30f;
    int winner=0;
    C offset={};
    for(int rot=0;rot<4;rot++){
        float a=rot*.3926990817f;
        C phi={cosf(a),sinf(a)};
        float scores[2][16]={};
        for(int t=0;t<symbols;t++){
            C ref[8],metric[8]={};
            for(int k=0;k<8;k++)ref[k]=target(v,8*t+k)*phi.conj();
            for(int j=0;j<8;j++)for(int k=0;k<8;k++)
                metric[j]=metric[j]+ref[k]*pulse[j][k].conj();
            float *old=scores[t&1],*dest=scores[1-(t&1)];
            unsigned mask=0;
            for(int next=0;next<16;next++){
                int cur=(next>>1)&1;
                
                // q previous = q next - (2*cur-1).
                int q=((next>>2)+1-2*cur)&3;
                int prev=(q<<2)|cur;
                float left=old[prev]+rotate(metric[next&3],-q).x;
                float right=old[prev|2]+rotate(metric[4|(next&3)],-q).x;
                dest[next]=right>left?right:left;
                if(right>left)mask|=1u<<next;
            }
            path[t]=(path[t]&0xffff0000u)|mask;
        }
        int state=0;
        for(int s=1;s<16;s++)if(scores[symbols&1][s]>scores[symbols&1][state])state=s;
        if(scores[symbols&1][state]>best){
            best=scores[symbols&1][state];winner=state;offset=phi;
            for(int t=0;t<symbols;t++)path[t]<<=16;
        }
    }
    // Return the simulated complex waveform for an independent check.
    for(int t=symbols-1;t>=0;t--){
        int cur=(winner>>1)&1;
        int q=((winner>>2)+1-2*cur)&3;
        int oldSign=(path[t]>>(16+winner))&1;
        int j=(oldSign<<2)|(winner&3);
        for(int k=0;k<8;k++){
            C sample=rotate(pulse[j][k]*offset,q)*16000.f;
            v[8*t+k]=uint16_t(int(roundf(sample.x)))|(uint32_t(uint16_t(int(roundf(sample.y))))<<16);
        }
        winner=(q<<2)|(oldSign<<1)|cur;
    }
}
}
