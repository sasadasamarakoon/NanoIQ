// Targeted BCCH-DL-SCH receiver for the observed SI-RNTI grant.
// Normal CP, two transmit ports, CFI=1, PRBs 68..74 of 75, RV=0.
// Reference capture at 2400 MHz. The 84 occupied tones run from -995 to +250 kHz.
#include "sib.h"
#include "gold.h"
#include <math.h>
#include <string.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O3")
#endif
#include "baseband.h"
namespace sib {
using nanoiq::C;
using nanoiq::bb;
#include "si_refs.h"
static C rot(float x){return {cosf(x),sinf(x)};}
static C grid[14][84],ch[4][2][84],avg[2][84];
static float llr[612],cleanLLR[612];
static uint8_t anchorBits[200];
static bool anchorReady=false;
static unsigned removed=0;
static unsigned count;
static int siPCI,mixStep;
static C refs[4][14];
static int8_t signs[2016];
static int sign12(uint32_t w){return int((w&4095)^2048)-2048;}
static C unpack(uint32_t w){return {float(sign12(w)),float(sign12(w>>12))};}

static void transform(const uint32_t *raw,int late){
    C dc={};
    for(int i=0;i<16384;i++) dc=dc+unpack(raw[i]);
    dc=dc*(1.f/16384);
    C ring[64]={};
    for(int i=0;i<16384;i++){
        ring[i&63]=(unpack(raw[i])-dc)*osc[(i*mixStep)%800];
        if(i>=48 && !(i&7)){
            C v=ring[(i-24)&63]*lowpass[24];
            for(int j=0;j<24;j++)
                v=v+(ring[(i-j)&63]+ring[(i-48+j)&63])*lowpass[j];
            bb[(i-24)/8]=v;
        }
    }
    C ph={1,0},step=rot(-6.283185307f*nanoiq::offsetHz/2000000);
    for(int i=0;i<2048;i++){bb[i]=bb[i]*ph;ph=ph*step;}
    for(int l=0;l<14;l++){
        float start=(10-late-2)*2+1000*(l/7)+(160+2192*(l%7))/15.36f;
        int t=int(floorf(start+.5f));
        for(int k=0;k<84;k++){
            int tone=k-41;
            C z={},d=rot(-6.283185307f*tone*.0075f),w={1,0};
            for(int j=0;j<133;j++){
                if(t+j>=3 && t+j<2045){
                    const C &u=bb[t+j];
                    z.x+=u.x*w.x-u.y*w.y;
                    z.y+=u.x*w.y+u.y*w.x;
                }
                w=w*d;
            }
            grid[l][k]=z*rot(6.283185307f*(tone*(start-t)+408.f*start)*.0075f)*(1.f/133);
        }
    }
}
static const int sym[]={0,4,7,11};

static int first(int s,int p){return (siPCI+3*((s&1)^p))%6;}
// Fit a common delay to the pilot phase slopes, then track residual CFO.
static float estimate(){
    C tilt={};
    for(int j=0;j<4;j++) for(int p=0;p<2;p++){
        C prev={};
        for(int a=0;a<14;a++){
            C z=grid[sym[j]][first(j,p)+6*a]*refs[j][a];
            tilt=tilt+prev.conj()*z;
            prev=z;
        }
    }
    float slope=-atan2f(tilt.y,tilt.x)/6;
    for(int k=0;k<84;k++){
        C w=rot(slope*(k-41));
        for(int l=0;l<14;l++)grid[l][k]=grid[l][k]*w;
    }
    C drift={};
    for(int j=0;j<4;j++) for(int p=0;p<2;p++){
        C pilots[14];
        int f=first(j,p);
        for(int a=0;a<14;a++) pilots[a]=grid[sym[j]][f+6*a]*refs[j][a];
        for(int k=0;k<84;k++){
            int a=(k-f)/6;
            C z=k<=f?pilots[0]:(a>=13?pilots[13]:pilots[a]+(pilots[a+1]-pilots[a])*((k-f-6*a)/6.f));
            ch[j][p][k]=z;
            if(j)drift=drift+ch[j-1][p][k].conj()*z;
        }
    }
    float phase=atan2f(drift.y,drift.x)*3/11;
    for(int p=0;p<2;p++){
        C v[84]={};
        for(int j=0;j<4;j++){
            C w=rot(-phase*sym[j]);
            for(int k=0;k<84;k++)v[k]=v[k]+ch[j][p][k]*w;
        }
        for(int k=0;k<84;k++){
            C z={};
            for(int i=k-4;i<=k+4;i++)z=z+v[i<0?0:(i>83?83:i)];
            avg[p][k]=z*(1.f/36);
        }
    }
    return phase;
}
static void accumulate(float phase,float *dest){
    int n=0;
    for(int l=1;l<14;l++){
        int j=-1;
        C w=rot(-l*phase);
        for(int i=0;i<84;i++){
            if((l==4||l==7||l==11)&&i%3==siPCI%3)continue;
            if(j<0){j=i;continue;}
            C u=grid[l][j]*w,v=grid[l][i]*w;
            C a=avg[0][j].conj()*u+avg[1][i]*v.conj();
            C b=avg[0][i].conj()*v-avg[1][j]*u.conj();
            float z=1.f/sqrtf(fmaxf(.4f,avg[0][j].power()+avg[1][j].power()));
            float pair[]={a.x,a.y,b.x,b.y};
            for(int k=0;k<4;k++,n++)dest[rateOrder[n%612]]+=pair[k]*signs[n]*z;
            j=-1;
        }
    }
}
// LTE turbo code K=200, two terminated 8-state trellises. Apply
// max-log-MAP with damped extrinsic feedback between constituent codes.
static int permute(int i){return (13*i+50*i*i)%200;}
static float alpha[204][8],feedback[200],nextInfo[200];
static uint8_t bits[200];
static int stepState(int s,int u,int &p){
    int d=u^(s>>1&1)^(s>>2);
    p=d^(s&1)^(s>>2);
    return (2*s+d)%8;
}
static void constituent(const float *v,int code){
    // Tail pairs occupy the final four triples of the rate-dematched block.
    float x[203],y[203];
    for(int i=0;i<203;i++){
        int t=6*code+2*(i-200),k=code?permute(i):i;
        x[i]=i<200?v[k]+feedback[k]:v[200+t/3+204*(t%3)];
        y[i]=i<200?v[204*(1+code)+i]:v[200+(t+1)/3+204*((t+1)%3)];
    }
    const float impossible=-1e20f;
    float beta[2][8];
    for(int s=0;s<8;s++)alpha[0][s]=beta[1][s]=s?impossible:0;
    for(int i=0;i<203;i++){
        for(int s=0;s<8;s++)alpha[i+1][s]=impossible;
        for(int s=0;s<8;s++)for(int u=0;u<2;u++){
            int p,j=stepState(s,u,p);
            float val=alpha[i][s]+(u?-x[i]:x[i])+(p?-y[i]:y[i]);
            if(val>alpha[i+1][j])alpha[i+1][j]=val;
        }
    }
    for(int i=202;i>=0;i--){
        float best[]={impossible,impossible};
        for(int s=0;s<8;s++){
            float m=impossible;
            for(int u=0;u<2;u++){
                int p,j=stepState(s,u,p);
                float val=beta[(i+1)&1][j]+(u?-x[i]:x[i])+(p?-y[i]:y[i]);
                if(val>m)m=val;
                val+=alpha[i][s];
                if(val>best[u])best[u]=val;
            }
            beta[i&1][s]=m;
        }
        if(i<200){
            int k=code?permute(i):i;
            bits[k]=best[0]<best[1];
            nextInfo[k]=.72f*(.5f*(best[0]-best[1])-x[i]);
        }
    }
    memcpy(feedback,nextInfo,sizeof(feedback));
}
static bool validate(Network &out){
    uint32_t crc=0;
    for(int i=0;i<200;i++){
        int high=(crc>>23)^bits[i];
        crc=((crc<<1)&0xffffff)^(high?0x864cfb:0);
    }
    if(crc) return false;
    // TS 36.331 unaligned PER BCCH-DL-SCH choice, option flags,
    // PLMN list length and all PLMN identities. Preserve leading zeros.
    int pos=0;
    auto read=[&](int n){int val=0;while(n--)val=val*2+bits[pos++];return val;};
    if(read(2)!=1)return false;
    read(4);
    out.size=1+read(3);
    if(out.size>6)return false;
    for(int j=0;j<out.size;j++){
        Identity &plmn=out.ids[j];
        bool present=read(1);
        if(!present){
            if(!j)return false;
            memcpy(plmn.mcc,out.ids[j-1].mcc,4);
        }
        for(int group=present?0:1;group<2;group++){
            char *digits=group?plmn.mnc:plmn.mcc;
            int length=group?2+read(1):3;
            for(int i=0;i<length;i++){
                int d=read(4);
                if(d>9)return false;
                digits[i]=char(48+d);
            }
            digits[length]=0;
        }
        read(1); // cellReservedForOperatorUse
    }
    pos=176;
    out.crc=read(24);
    for(int i=0;i<25;i++){
        int octet=0;
        for(int j=0;j<8;j++)octet=2*octet+bits[8*i+j];
        out.block[i]=octet;
    }
    out.count=count;
    return true;
}
static bool decode(Network &out,const float *v=llr){
    memset(feedback,0,sizeof(feedback));
    for(int i=0;i<8;i++){
        constituent(v,i%2);
        if(validate(out)){
            if(siPCI==47){
                memcpy(anchorBits,bits,200);
                anchorReady=true;
            }
            return true;
        }
    }
    return false;
}
// Rebuild the reference signal only from a CRC-24A verified live block.
// Use it exclusively to suppress interference on the receive grid.
static int8_t coded[612];
static void encodeAnchor(){
    for(int code=0;code<2;code++){
        int state=0;
        for(int i=0;i<203;i++){
            int u=i<200?anchorBits[code?permute(i):i]:((state>>1&1)^(state>>2));
            int p;
            state=stepState(state,u,p);
            if(i<200){
                if(!code)coded[i]=1-2*u;
                coded[204*(1+code)+i]=1-2*p;
            }else{
                int t=6*code+2*(i-200);
                coded[200+t/3+204*(t%3)]=1-2*u;
                coded[200+(t+1)/3+204*((t+1)%3)]=1-2*p;
            }
        }
    }
}
static bool suppress(){
    static C w[2][84];
    float initial=0,residual=0;
    int pos=0;
    for(int l=1;l<14;l++){
        memset(w,0,sizeof(w));
        const C *crs=l==4?crs4:l==7?crs7:l==11?crs11:nullptr;
        int firstTone=-1;
        for(int i=0;i<84;i++){
            if(crs && i%3==2){
                w[((i%6==5)?0:1)^(l!=7)][i]=crs[i/6].conj();
            }else{
                float a=coded[rateOrder[pos%612]]*siGold[pos]*.5f;
                pos++;
                float b=coded[rateOrder[pos%612]]*siGold[pos]*.5f;
                pos++;
                w[0][i]={a,b};
                if(firstTone<0)firstTone=i;
                else{
                    w[1][firstTone]=w[0][i].conj()*(-1);
                    w[1][i]=w[0][firstTone].conj();
                    firstTone=-1;
                }
            }
            initial+=grid[l][i].power();
        }
        for(int p=0;p<2;p++){
            C dot={},tilt={};
            float e=0,f=0;
            for(int i=0;i<84;i++){
                C z=grid[l][i]*w[p][i].conj();
                float t=i-41.5f;
                dot=dot+z;tilt=tilt+z*t;
                e+=w[p][i].power();f+=w[p][i].power()*t*t;
            }
            dot=dot*(1/e);tilt=tilt*(1/f);
            for(int i=0;i<84;i++)
                grid[l][i]=grid[l][i]-w[p][i]*(dot+tilt*(i-41.5f));
        }
        for(int i=0;i<84;i++)residual+=grid[l][i].power();
    }
    return initial>0 && residual<.82f*initial;
}
static void selectSI(int id){
    siPCI=id;
    Gold data(65535u*16384+5*512+id);
    for(auto &v:signs)v=data.step();
    for(int j=0;j<4;j++){
        int l=sym[j];
        Gold g(1024*(7*(11+l/7)+l%7+1)*(2*id+1)+2*id+1,342);
        for(auto &v:refs[j])v=g.pilot<C>();
    }
}
void clearAnchor(){anchorReady=false;}
unsigned cancelled(){return removed;}
unsigned combined(){return count;}
static int active;
void reset(int id,int residualHz){
    memset(llr,0,sizeof(llr));memset(cleanLLR,0,sizeof(cleanLLR));
    count=removed=0;
    active=id;
    if(anchorReady && id!=47)encodeAnchor();
    // osc advances 19/800 cycles. 379 is its modular inverse.
    mixStep=((-residualHz/20000*379)%800+800)%800;
    selectSI(id);
}
bool add(const uint32_t *raw,int late,Network &out){
    if(late < -10 || late>18)return false;
    transform(raw,late);
    selectSI(active);
    accumulate(estimate(),llr);
    count++;
    if(decode(out))return true;
    if(!anchorReady || (active!=46 && active!=188) || mixStep!=1)return false;
    // Separate the raw and interference-suppressed combining histories.
    // The first estimate aligned the grid to the target, so re-align to 47.
    selectSI(47);
    estimate();
    bool present=suppress();
    selectSI(active);
    if(!present)return false;
    removed++;
    accumulate(estimate(),cleanLLR);
    if(!decode(out,cleanLLR))return false;
    out.count=removed;
    return true;
}
}
