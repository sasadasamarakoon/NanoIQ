// Digital lab vector. 3GPP TS 36.211 sections 5.7.1 through 5.7.3.
// This function only fills RAM and does not access the radio.
#include "prach.h"
#include "baseband.h"
#include <math.h>
#include <string.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O3")
#endif
namespace prach {
using nanoiq::C;
using nanoiq::bb;
static constexpr int N=1536,CP=198,L=839,root=129;
static C phase(int a,int q){
    float w=6.283185307179586f*(a%q)/q;
    return {cosf(w),sinf(w)};
}
// Unscaled positive-sign transform. The three interleaved 512-bin
// subtransforms share a twiddle table in the unused end of bb.
static void inverse512(C *v,const C *tw){
    for(int i=1,j=0;i<512;i++){
        int b=256;
        while(j&b){j^=b;b>>=1;}
        j|=b;
        if(i<j){C a=v[i];v[i]=v[j];v[j]=a;}
    }
    for(int h=1;h<512;h*=2){
        for(int i=0;i<512;i+=2*h)for(int j=0;j<h;j++){
            C a=v[i+j],b=v[i+j+h]*tw[j*(256/h)];
            v[i+j]=a+b;
            v[i+j+h]=a-b;
        }
    }
}
static uint32_t pack(C a){
    const float scale=12000.f/L;
    int i=int(roundf(a.x*scale)),q=int(roundf(a.y*scale));
    return uint32_t(uint16_t(i))|(uint32_t(uint16_t(q))<<16);
}
void generate(uint32_t *out){
    // Synthetic six-RB layout at baseband. Logical root 0, no shift.
    // Zadoff-Chu x[n]=exp(-j*pi*129*n*(n+1)/839).
    // x[n+m]=x[n]x[m]exp(-j*2*pi*129*m*n/839), so the DFT at
    // k=129*m mod 839 equals sum(x) times conj(x[m]).
    memset(bb,0,N*sizeof(C));
    C sum={};
    for(int m=0;m<L;m++){
        C a=phase(-root*(m*(m+1)/2),L);
        sum=sum+a;
        int k=(root*m)%L;
        // phi + 12*(k0+1/2) = 7 + 12*(-36+1/2) = -419.
        int bin=(k+N-419)%N;
        bb[512*(bin%3)+bin/3]=a.conj();
    }
    for(int i=0;i<N;i++)bb[i]=bb[i]*sum;
    C *w=bb+N;
    for(int i=0;i<256;i++)w[i]=phase(i,512);
    for(int r=0;r<3;r++)inverse512(bb+512*r,w);
    const C z=phase(1,3);
    for(int t=0;t<512;t++){
        C a=bb[t],p=phase(t,N),b=bb[512+t]*p,c=bb[1024+t]*(p*p);
        out[CP+t]=pack(a+b+c);
        out[CP+t+512]=pack(a+b*z+c*z.conj());
        out[CP+t+1024]=pack(a+b*z.conj()+c*z);
    }
    memcpy(out,out+N,CP*sizeof(uint32_t));
    memset(out+CP+N,0,(length-N-CP)*sizeof(uint32_t));
}
}
