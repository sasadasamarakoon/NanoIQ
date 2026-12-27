// LTE normal-CP TDD receiver for nRF52840. All working memory is statically
// allocated or bounded. TS 36.211 sections 6.6, 6.10, 6.11 and TS 36.212.
#include "pbch.h"
#include <math.h>
#include <string.h>
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC optimize ("O3")
#endif
#include "baseband.h"
#include "gold.h"
namespace nanoiq { int offsetHz=0; C bb[2048]; }
namespace pbch {
using nanoiq::C;
using nanoiq::bb;
#include "references.h"
#include "search_refs.h"
static int pci=cell;
static int8_t pn[1920];
static C pilotRef[2][12];
static float anchorPhase;
static void selectPCI(int id){
    pci=id;
    Gold seq(id);
    for(int i=0;i<1920;i++)pn[i]=seq.step();
    for(int b=0;b<2;b++){
        Gold rs(1024*(15+4*b)*(2*pci+1)+2*pci+1,208);
        for(int i=0;i<12;i++)pilotRef[b][i]=rs.pilot<C>();
    }
}
static C rot(float a){return {cosf(a),sinf(a)};}
static C grid[5][72],ch[2][72],est[2][2][72];
static float soft[480];
static int tone(int i){return i<36?i-36:i-35;}
static int s12(uint32_t w){return int((w&4095)^2048)-2048;}
static C unpack(uint32_t w){return {float(s12(w)),float(s12(w>>12))};}

// Process once per snapshot. Remove ADC offset and mix the +500 kHz IF
// to DC, then low-pass and decimate by 8 using a rolling buffer.
static void baseband(const uint32_t *raw,int if100=5){
    static C mix[160];
    static int prev=-100;
    if(if100!=prev){
        for(int i=0;i<160;i++)mix[i]=rot(-6.283185307f*i*if100/160);
        prev=if100;
    }
    C avg={};
    for(int i=0;i<16384;i++) avg=avg+unpack(raw[i]);
    avg=avg*(1.f/16384);
    C ring[64]={};
    for(int i=0;i<16384;i++){
        ring[i&63]=(unpack(raw[i])-avg)*mix[i%160];
        if(i>=48 && !(i&7)){
            C v=ring[(i-24)&63]*taps[24];
            for(int j=0;j<24;j++)
                v=v+(ring[(i-j)&63]+ring[(i-48+j)&63])*taps[j];
            bb[(i-24)/8]=v;
        }
    }
}

// Look for the subframe-0 secondary synchronization sequence late enough
// that this same burst contains all four PBCH symbols.
static int locate(float &score){
    float energy=0;
    for(int i=864;i<864+133;i++) energy+=bb[i].power();
    int best=0;
    score=0;
    for(int i=864;i<=1911;i++){
        C sum={};
        for(int j=0;j<133;j++){
            const C &a=bb[i+j],&b=syncRef[j];
            sum.x+=a.x*b.x-a.y*b.y;
            sum.y+=a.x*b.y+a.y*b.x;
        }
        float s=sum.power()/(energy+1.e-6f);
        if(s>score){score=s;best=i;}
        energy+=bb[i+133].power()-bb[i].power();
    }
    return best;
}

// Direct DFT of the central six resource blocks. 15 kHz is 3/400
// cycles per decimated sample. Account for fractional symbol starts.
static void transform(int pos){
    for(int l=0;l<5;l++){
        float start=pos-(6-l)*(2192.f/15.36f)-2;
        int t=int(start+.5f);
        for(int i=0;i<72;i++){
            int k=tone(i),step=3*k;
            C z={};
            for(int j=0,a=0;j<133;j++){
                const C &u=bb[t+j],&v=phasors[a];
                z.x+=u.x*v.x-u.y*v.y;
                z.y+=u.x*v.y+u.y*v.x;
                a+=step;
                if(a<0) a+=400;
                if(a>=400) a-=400;
            }
            grid[l][i]=z*rot(6.283185307f*(start-t)*k*.0075f)*(1.f/133);
        }
    }
}
static float estimate(){
    C drift={};
    for(int p=0;p<2;p++){
        for(int b=0;b<2;b++){
            int first=(pci+3*(p^b))%6;
            C pilot[12];
            for(int m=0;m<12;m++){
                int i=first+6*m;
                pilot[m]=grid[b*4][i]*pilotRef[b][m]*rot(.09424778f*tone(i));
            }
            for(int i=0;i<72;i++){
                int m=(i-first)/6;
                C val;
                if(i<=first) val=pilot[0];
                else if(m>=11) val=pilot[11];
                else {
                    int j=first+6*m;
                    float f=float(tone(i)-tone(j))/(tone(j+6)-tone(j));
                    val=pilot[m]+(pilot[m+1]-pilot[m])*f;
                }
                est[b][p][i]=val;
                if(b) drift=drift+est[0][p][i].conj()*val;
            }
        }
    }
    float phase=atan2f(drift.y,drift.x);
    C adjust=rot(-phase);
    for(int p=0;p<2;p++) for(int i=0;i<72;i++){
        C sum={};
        for(int j=i-3;j<=i+3;j++){
            int a=j<0?0:(j>71?71:j);
            sum=sum+est[0][p][a]+est[1][p][a]*adjust;
        }
        ch[p][i]=sum*rot(-.09424778f*tone(i))*(1.f/14);
    }
    return phase;
}
static void equalize(float phase,int ports){
    int n=0;
    for(int l=0;l<4;l++){
        C r=rot(-l*phase*.25f);
        int j=-1;
        for(int i=0;i<72;i++){
            if(l<2 && i%3==pci%3) continue;
            if(j<0){j=i;continue;}
            C u=grid[l][j]*r,v=grid[l][i]*r;
            C a=ch[0][j].conj()*u,b=ch[0][i].conj()*v;
            if(ports==2){
                a=a+ch[1][i]*v.conj();
                b=b-ch[1][j]*u.conj();
            }
            soft[n++]=a.x; soft[n++]=a.y;
            soft[n++]=b.x; soft[n++]=b.y;
            j=-1;
        }
    }
}
// Decode four possible frame phases. Tail-biting Viterbi with three
// passes, tracing the middle copy. Check the antenna-specific CRC mask.
static uint8_t path[120][64];
static float metric[40][64];
static bool viterbi(int q,int ports,Result &r){
    float llr[3][40]={};
    for(int i=0;i<480;i++)
        llr[(i/40)%3][order[i%40]]+=soft[i]*pn[480*q+i];
    for(int t=0;t<40;t++) for(int j=0;j<64;j++){
        metric[t][j]=(__builtin_parity(j&109)?-1:1)*llr[0][t]
                    +(__builtin_parity(j&79)?-1:1)*llr[1][t]
                    +(__builtin_parity(j&87)?-1:1)*llr[2][t];
    }
    float costs[2][64]={};
    for(int i=0;i<120;i++){
        float *prev=costs[i&1],*next=costs[1-(i&1)];
        for(int j=0;j<64;j++){
            float m=metric[i%40][j];
            float a=prev[j>>1]+m,b=prev[(j>>1)+32]-m;
            next[j]=a>=b?a:b;
            path[i][j]=(j>>1)+(b>a?32:0);
        }
    }
    int state=0;
    for(int j=1;j<64;j++) if(costs[0][j]>costs[0][state]) state=j;
    for(int i=119;i>=80;i--) state=path[i][state];
    int end=state;
    uint64_t bits=0;
    for(int i=79;i>=40;i--){
        bits=(bits<<1)|(state&1);
        state=path[i][state];
    }
    if(state!=end) return false;
    uint32_t payload=0;
    uint16_t crc=0,check=0;
    for(int i=0;i<24;i++,bits>>=1){
        int b=bits&1;
        payload=(payload<<1)|b;
        crc=(crc<<1)^(((crc>>15)^b)?0x1021:0);
    }
    for(int i=0;i<16;i++,bits>>=1) check=(check<<1)|(bits&1);
    if((payload>>21)>=6 || (crc^(ports==2?65535:0))!=check) return false;
    r.payload=payload;
    r.sfn=((payload>>10)&255)*4+q;
    r.ports=ports;
    r.crc=crc;
    return true;
}

bool readBlock(const uint32_t *raw,Result &r){
    baseband(raw);
    int pos=locate(r.score);
    r.position=pos;
    if(r.score<.30f) return false;
    float best=-1;
    int hz=0;
    for(int f=-6000;f<=6000;f+=1000){
        C z={},w={1,0},d=rot(-6.283185307f*f/2000000);
        for(int j=0;j<133;j++){z=z+bb[pos+j]*syncRef[j]*w;w=w*d;}
        if(z.power()>best){best=z.power();hz=f;}
    }
    C w={1,0},d=rot(-6.283185307f*hz/2000000);
    for(int i=0;i<2048;i++){bb[i]=bb[i]*w;w=w*d;}
    selectPCI(cell);
    transform(pos);
    float phase=estimate();
    anchorPhase=phase;
    int hits=0;
    for(int ports=2;ports>0;ports--){
        equalize(phase,ports);
        for(int q=0;q<4;q++) if(viterbi(q,ports,r)) hits++;
    }
    if(hits==1)nanoiq::offsetHz=hz;
    return hits==1;
}
// DFT of the 62 sync tones, at 2 MS/s. An early window stays in the CP.
static void syncDFT(float pos,C *out){
    int t=int(pos+.5f)-2;
    for(int i=0;i<62;i++){
        int k=i<31?i-31:i-30,step=3*k;
        C z={};
        for(int j=0,a=0;j<133;j++){
            const C &u=bb[t+j],&v=phasors[a];
            z.x+=u.x*v.x-u.y*v.y;
            z.y+=u.x*v.y+u.y*v.x;
            a+=step;
            if(a<0)a+=400;
            if(a>=400)a-=400;
        }
        out[i]=z*rot(6.283185307f*k*(pos-t)*.0075f)*(1.f/133);
    }
}
static C correlate(const C *y,int id,int half){
    const int8_t *seq=sss+62*(2*id+half);
    C z={};
    for(int k=0;k<62;k++){
        z.x+=seq[k]*y[k].x;
        z.y+=seq[k]*y[k].y;
    }
    return z;
}
static void decodeCandidate(Detection &d,int pos){
    selectPCI(d.pci);
    d.mib.position=pos;
    d.mib.score=d.secondary;
    transform(pos);
    float phase=estimate();
    int hits=0;
    for(int ports=2;ports>0;ports--){
        equalize(phase,ports);
        for(int q=0;q<4;q++)if(viterbi(q,ports,d.mib))hits++;
    }
    d.hasMib=hits==1;
}
// Unassisted cell search on a new frequency. Use the PSS to estimate
// timing and equalize the preceding SSS, then try all groups and halves.
bool search(const uint32_t *raw,int if100,Detection &d){
    baseband(raw,if100);
    const C *refs[]={pss25,pss29,pss34};
    const C *roots[]={zc25,zc29,zc34};
    float best=.24f;
    int which=-1,pos=0;
    for(int i=438;i<=1908;i+=2){
        C sums[3]={};
        float energy=1.e-6f;
        for(int j=0;j<67;j++){
            const C &v=bb[i+j*2];
            energy+=v.power();
            for(int u=0;u<3;u++){
                const C &r=refs[u][j];
                sums[u].x+=v.x*r.x-v.y*r.y;
                sums[u].y+=v.y*r.x+v.x*r.y;
            }
        }
        for(int u=0;u<3;u++){
            float score=sums[u].power()/energy;
            if(score>best){best=score;pos=i;which=u;}
        }
    }
    if(which<0)return false;
    C a[62],b[62];
    const float sPos=pos-6592.f/15.36f;
    syncDFT(pos,a);syncDFT(sPos,b);
    float ea=0,eb=0;
    for(int i=0;i<62;i++){
        ea+=a[i].power();eb+=b[i].power();
        b[i]=b[i]*(a[i]*roots[which][i]).conj();
    }
    float score=.22f;
    int match=-1,half=0;
    for(int id=which;id<504;id+=3)for(int h=0;h<2;h++){
        float v=correlate(b,id,h).power()/(ea*eb+1.e-9f);
        if(v>score){match=id;score=v;half=h;}
    }
    if(match<0)return false;
    d={match,half,best,score,false,{}};
    d.mib.position=int(sPos+.5f);
    if(!half && sPos>=864)decodeCandidate(d,d.mib.position);
    return true;
}
// Reacquire the detected PCI near the predicted subframe-zero SSS.
// Each follow-up uses a fresh PBCH, including its own CRC and SFN.
bool follow(const uint32_t *raw,int if100,int predicted,Detection &d){
    if(raw){
        if(predicted<930 || predicted>1840)return false;
        baseband(raw,if100);
    }
    static C ref[133];
    static int prev=-1;
    if(prev!=d.pci){
        float e=0;
        for(int j=0;j<133;j++){
            C z={};
            for(int k=0;k<62;k++){
                int t=k<31?k-31:k-30;
                z=z+phasors[(3*t*j+12800)%400]*sss[124*d.pci+k];
            }
            ref[j]=z;
            e+=z.power();
        }
        float scale=1/sqrtf(e);
        for(auto &v:ref)v=v*scale;
        prev=d.pci;
    }
    int pos=0;
    float best=.16f;
    int start=raw?predicted-60:864,end=raw?predicted+60:1911;
    if(!raw)best=.22f;
    for(int i=start;i<=end;i++){
        float energy=1.e-6f;
        C sum={};
        for(int j=0;j<133;j++){
            energy+=bb[i+j].power();
            sum=sum+bb[i+j]*ref[j];
        }
        float score=sum.power()/energy;
        if(score>best){best=score;pos=i;}
    }
    if(!pos)return false;
    d.secondary=best;
    d.half=0;
    decodeCandidate(d,pos);
    return d.hasMib;
}
// Reuse the baseband samples from readBlock on the same carrier.
bool target(int id,Detection &d){
    d={id,0,0,0,false,{}};
    return follow(nullptr,5,0,d);
}
// Remove the serving cell's SSS and its nearest delayed components.
// Only a separate CRC-valid PBCH identifies a neighbour in this path.
static int weaker(int pos,float &best){
    C y[62];
    syncDFT(pos,y);
    for(int n=-1;n<=1;n++){
        C w[62],dot={};
        for(int i=0;i<62;i++){
            w[i]=rot(n*6.283185307f*(i<31?i-31:i-30)/62)*sss[124*cell+i];
            dot=dot+y[i]*w[i].conj();
        }
        for(int i=0;i<62;i++)y[i]=y[i]-w[i]*(dot*(1.f/62));
    }
    float e=0;
    for(C v:y)e+=v.power();
    best=.11f;
    int id=-1;
    for(int p=0;p<504;p++)if(p!=cell){
        float score=correlate(y,p,0).power()/(62*e+1.e-9f);
        if(score>best){best=score;id=p;}
    }
    return id;
}
// Reconstruct only the CRC-verified serving PBCH in memory. Project its
// two transmit-port waveforms out of the received symbols. No RF output.
static C model[2][4][72];
static void subtractServing(const Result &r){
    uint64_t word=(uint64_t(r.payload)<<16)|(r.crc^65535);
    int8_t coded[120];
    const int polys[]={109,79,87};
    for(int i=0;i<40;i++){
        int reg=0;
        for(int j=0;j<7;j++)reg|=int((word>>(39-(order[i]+40-j)%40))&1)<<j;
        for(int c=0;c<3;c++)coded[c*40+i]=1-2*__builtin_parity(reg&polys[c]);
    }
    memset(model,0,sizeof(model));
    int j=0;
    for(int l=0;l<4;l++){
        int first=-1;
        C derotate=rot(-anchorPhase*l/4);
        for(int i=0;i<72;i++){
            grid[l][i]=grid[l][i]*derotate*rot(.09424778f*tone(i));
            if(l<2 && i%3==cell%3)continue;
            int idx=(r.sfn%4)*480+j;
            C s={coded[j%120]*pn[idx]*.5f,coded[(j+1)%120]*pn[idx+1]*.5f};
            j+=2;
            model[0][l][i]=s;
            if(first<0)first=i;
            else{
                model[1][l][first]=s.conj()*(-1);
                model[1][l][i]=model[0][l][first].conj();
                first=-1;
            }
        }
    }
    for(int p=0;p<2;p++)for(int m=0;m<12;m++)
        model[p][0][(cell+3*p)%6+6*m]=pilotRef[0][m].conj();
    const int delays[]={0,1,-1,2,-2};
    for(int rep=0;rep<2;rep++)for(int p=0;p<2;p++)for(int delay:delays){
        C coeff={},w[72];
        for(int i=0;i<72;i++)w[i]=rot(6.283185307f*delay*tone(i)/72);
        for(int l=0;l<4;l++)for(int i=0;i<72;i++)
            coeff=coeff+grid[l][i]*(model[p][l][i]*w[i]).conj();
        coeff=coeff*(1.f/132);
        for(int l=0;l<4;l++)for(int i=0;i<72;i++)
            grid[l][i]=grid[l][i]-model[p][l][i]*w[i]*coeff;
    }
}
bool neighbour(const Result &anchor,Detection &d){
    if(anchor.ports!=2)return false;
    float score;
    int p=weaker(anchor.position,score);
    if(p<0)return false;
    subtractServing(anchor);
    selectPCI(p);
    C a={};
    for(int m=0;m<12;m++)a=a+grid[0][p%6+6*m]*pilotRef[0][m];
    for(int k=0;k<72;k++){ch[0][k]=a*(1.f/12);ch[1][k]={};}
    equalize(0,2);
    d={p,0,0,score,false,{}};
    d.mib.score=score;
    d.mib.position=anchor.position;
    if(!viterbi(anchor.sfn%4,2,d.mib)||d.mib.sfn!=anchor.sfn)return false;
    d.hasMib=true;
    return true;
}
}
