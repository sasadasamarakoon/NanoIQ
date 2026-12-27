import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
deps=Path(__file__).resolve().parents[3]/'work'/'deps'
if deps.is_dir():sys.path.append(str(deps))
from mib import gold, P, GEN, PRE, crc, integer
import numpy as np
import time
PCI=47
SF=0
def pilot(l,p):
    init=1024*(7*(1+2*SF+l//7)+l%7+1)*(2*PCI+1)+2*PCI+1
    c=gold(init,440)[70:370]
    ref=(c[::2]+1j*c[1::2])/np.sqrt(2)
    idx=np.arange((PCI+(p^(l%7==4))*3)%6,900,6)
    return idx,ref
tones=np.r_[-450:0,1:451]
def extract(x,f,err):
    x=x-x.mean()
    # first sample ~10 us before subframe
    pos=10-err-2
    k=np.rint((2393.5-f)*1e6/5000).astype(int)+3*tones
    mask=abs(k)<300
    starts=16*(pos+np.repeat([0,500],7))+(160+2192*(np.arange(14)%7))/1.92
    a=np.rint(starts).astype(int)
    # Cyclic prefix phase gives residual carrier error after the nominal IF.
    cp=a[:,None]+np.arange(-25,18)
    cp=cp[(cp>=0)&(cp+1067<len(x))]
    off=np.angle(np.vdot(x[cp],x[cp+1067])*np.exp(-2j*np.pi*(2393.5-f)/.015))*15000/(2*np.pi)
    x=x*np.exp(-2j*np.pi*off*np.arange(len(x))/16e6)
    g=np.fft.fft(x[a[:,None]+np.arange(1067)],3200)[:,k%3200]
    g*=np.exp(-2j*np.pi*(a[:,None]*(2393.5-f)/16+(a-starts)[:,None]*tones*15000/16e6))/1067
    return g,mask
def quality(g,mask):
    lags=np.arange(-5,5,.25)
    vals=[]
    for p in (0,1):
        for l in [0,4,7,11]:
            idx,r=pilot(l,p)
            y=g[l,idx]*r.conj()
            z=y[mask[idx]]
            scores=abs(np.exp(2j*np.pi*tones[idx][mask[idx]]*lags[:,None]*.015)@z)**2/(np.sum(abs(z)**2)*len(z))
            vals.append(scores)
    power=np.mean(vals,axis=0)
    return lags[power.argmax()],power.max()
def equal(g,m):
    # Estimate timing and common phase from the two transmit ports
    lag,q=quality(g,m)
    g=g*np.exp(2j*np.pi*tones*lag*.015)
    C=np.where(m)[0]
    H=np.zeros((4,2,len(C)),complex)
    for j,l in enumerate([0,4,7,11]):
        for p in [0,1]:
            ii,ref=pilot(l,p)
            z=g[l,ii]*ref.conj()
            v=m[ii]
            H[j,p]=np.interp(tones[C],tones[ii[v]],z[v])
    phase=np.unwrap(np.angle((H[0].conj()*H).sum(axis=(1,2))))
    ls=np.array([0,4,7,11])
    slope=np.polyfit(ls,phase,1)[0]
    h=(H*np.exp(-1j*ls[:,None,None]*slope)).mean(0)
    h=np.stack([np.convolve(np.pad(v,(4,4),mode='edge'),np.ones(9)/9,'valid') for v in h])
    g=g*np.exp(-1j*np.arange(14)[:,None]*slope)
    out=np.zeros((14,900),complex)
    for l in range(14):
        ii=np.arange(900)
        if l in ls:ii=ii[ii%3!=2]
        if l==13 and SF in [0,5]:ii=ii[(ii<414)|(ii>=486)]
        pairs=ii.reshape(-1,2)
        a,b=pairs[m[pairs].all(1)].T
        u,v=g[l,a],g[l,b]
        w=np.maximum(.4,(abs(h[:,a-C[0]])**2).sum(0))**.5
        out[l,a]=(h[0,a-C[0]].conj()*u+h[1,b-C[0]]*v.conj())/w
        out[l,b]=(h[0,b-C[0]].conj()*v-h[1,a-C[0]]*u.conj())/w
    return out,q
def regs(cfi,mi):
    fi=[(47+75*i//2)%150 for i in range(4)]
    rest=[i for i in range(150) if i not in fi]
    hi=[rest[(47+i+j*146//3)%146] for i in range(mi*10) for j in range(3)]
    rr=[]
    for l in range(cfi):
        for i in range(150 if not l else 225):
            if l==0 and (i in fi or i in hi):continue
            a=i*(4 if l else 6)
            ind=np.arange(4)+a if l else np.array([0,1,3,4])+a
            rr.append((a,l,ind))
    return sorted(rr,key=lambda e:e[:2])
def llrs(g,cfi,mi):
    r=regs(cfi,mi)
    vals=np.stack([g[l,ind] for _,l,ind in r])
    N=len(r);M=((N+31)//32)*32
    order=np.arange(M).reshape(-1,32)[:,P].T.ravel()-(M-N)
    order=order[order>=0]
    y=np.zeros_like(vals)
    y[np.roll(order,-47)]=vals
    data=y[:N//9*9].ravel().view(float)
    return data*gold(SF*512+47,len(data))
def check(x,L):
    K=L+16
    M=((K+31)//32)*32
    ind=np.arange(M).reshape(-1,32)[:,P].T.ravel()-(M-K)
    ind=ind[ind>=0]
    out=np.zeros((len(x),3*K))
    for i in range(0,x.shape[1],3*K):
        v=x[:,i:i+3*K]
        out[:,:v.shape[1]]+=v
    y=np.empty_like(out.reshape(-1,3,K))
    y[:,:,ind]=out.reshape(-1,3,K)
    metric=(y.transpose(0,2,1)@GEN.T).transpose(1,0,2).reshape(K,len(x),2,64)
    cost=np.zeros((len(x),64))
    paths=[]
    for i in range(K*3):
        scores=cost[:,PRE]+metric[i%K]
        cost=scores.max(axis=1)
        paths.append(scores.argmax(axis=1))
    idx=cost.argmax(axis=1)
    rows=np.arange(len(x))
    states=[idx]
    for choice in paths[::-1]:
        idx=(idx>>1)+32*choice[rows,idx]
        states.append(idx)
    for i,b in enumerate((np.array(states[K:2*K])[::-1].T&1)):
        if crc(b[:L])^integer(b[L:])==65535:
            yield i,''.join(map(str,b[:L]))

def grants(g):
    for agg in [4,8]:
        xx=[]
        for cfi in [1,2,3]:
            for mi in [0,1,2]:
                r=llrs(g,cfi,mi)
                for j in range(0,16,agg):
                    v=r[j*72:(j+agg)*72]
                    xx.append(v if len(v)==agg*72 else np.zeros(agg*72))
        for i,b in check(np.stack(xx),30):
            if b.startswith('10'):
                yield i//(48//agg)+1,b

def undo(x,K=200,rv=0):
    D=K+4;R=(D+31)//32;M=R*32
    idx=np.arange(M).reshape(R,32)[:,P[16:]+P[:16]].T.ravel()
    m=np.r_[idx,np.stack([idx+M,((idx+1)%M)+2*M],axis=1).ravel()]
    m=np.roll(m,-R*(24*rv+2))
    m=m[m%M>=M-D]
    y=np.bincount(np.resize(m,len(x)),weights=x,minlength=M*3).reshape(3,M)[:,-D:]
    return y
def checkcrc(b):
    r=0
    for bit in b:
        h=(r>>23)^int(bit)
        r=((r<<1)&0xffffff)^(0x864cfb if h else 0)
    return r
# TS 36.213 table 7.1.7.2.1-1, SI-RNTI format 1A
TBS=[[32,56],[56,88],[72,144],[104,176],[120,208],[144,224],[176,256],[224,328],[256,392],[296,456],[328,504],[376,584],[440,680],[488,744],[552,840],[600,904],[632,968],[696,1064],[776,1160],[840,1288],[904,1384],[1000,1480],[1064,1608],[1128,1736],[1192,1800],[1256,1864],[1480,2216]]

def payload(g,cfi,b):
    length,start=divmod(int(b[2:14],2),75)
    length+=1
    if length+start>75:length,start=77-length,74-start
    itbs=int(b[14:19],2)
    if itbs>=27 or length+start>75:return
    K=TBS[itbs][int(b[27])]+24
    data=[]
    for l in range(cfi,14):
        ii=np.arange(start*12,(start+length)*12)
        if l in (4,7,11):ii=ii[ii%3!=2]
        if (l==13 and SF in (0,5)) or (SF==0 and 7<=l<=10):ii=ii[(ii<414)|(ii>=486)]
        data.append(g[l,ii])
    x=np.concatenate(data).view(float)
    if len(x)<K or not np.any(x):return
    y=undo(x*gold(65535*16384+SF*512+47,len(x)),K,int(b[24:26],2))
    return turbo(y,K)
def asn(raw):
    if checkcrc(np.unpackbits(np.frombuffer(raw,'u1'))):raise ValueError('CRC error')
    from pycrate_asn1dir import RRCLTE
    obj=RRCLTE.EUTRA_RRC_Definitions.BCCH_DL_SCH_Message
    obj.from_uper(raw[:-3])
    return obj.get_val()['message'][1]

def read2(raw):
    name,v=asn(raw)
    if name!='systemInformation':return
    return dict(v['criticalExtensions'][1]['sib-TypeAndInfo']).get('sib2')

def capture(s,sub,notify,cancel):
    global SF
    SF=sub%10
    grid=np.zeros((14,900),complex)
    weights=np.zeros(900)
    for i,f in enumerate([2386,2388,2390,2392,2394,2396,2398,2400,2387,2389,2391,2393,2395,2397,2399]):
        if cancel():return
        s.write(f'sf {f} {4+sub}\n'.encode())
        h=s.readline().strip().split()
        if h==[b'NO',b'LOCK']:raise ValueError('Timing expired')
        if len(h)!=4 or h[0]!=b'SF':raise ValueError('No timed capture available')
        raw=s.read(65536)
        if len(raw)!=65536 or s.readline().strip()!=b'END':raise ValueError('Incomplete USB capture')
        w=np.frombuffer(raw,'<u4')
        def part(v):return ((v&4095).astype(np.int16)^2048)-2048
        err=int(h[2])
        if abs(err)>6:continue
        y,q=equal(*extract(part(w)+1j*part(w>>12),f,err))
        weight=np.clip((1400000-abs((2393.5-f)*1e6+tones*15000))/650000,0,1)*q
        grid+=weight*y
        weights+=weight
        notify(stage=f'Frame +{sub//10}, subframe {SF} | slice {i+1}/15')
    grid/=np.maximum(weights,.005)
    for cfi,b in dict.fromkeys(grants(grid)):
        notify(stage='Checking broadcast data',grant=b)
        raw=payload(grid,cfi,b)
        if raw:
            msg=read2(raw)
            if msg:
                import json
                return dict(data=json.loads(json.dumps(msg,default=str)),block=raw.hex(),at=time.time(),sub=sub)

QPP={56: (19, 42), 80: (11, 20), 96: (11, 24), 112: (41, 84), 128: (15, 32), 144: (17, 108), 168: (101, 84), 200: (13, 50), 232: (85, 58), 248: (33, 62), 280: (103, 210), 320: (21, 120), 352: (21, 44), 400: (151, 40), 416: (25, 52), 464: (247, 58), 480: (89, 180), 512: (31, 64), 528: (17, 66), 576: (65, 96), 608: (37, 76), 624: (41, 234), 656: (185, 82), 704: (155, 44), 720: (79, 120), 768: (217, 48), 800: (17, 80), 864: (17, 48), 928: (15, 58), 992: (65, 124), 1024: (31, 64), 1088: (171, 204), 1152: (35, 72), 1184: (19, 74), 1216: (39, 76), 1280: (199, 240), 1312: (21, 82), 1408: (43, 88), 1504: (49, 846), 1632: (25, 102), 1760: (27, 110), 1824: (29, 114), 1888: (45, 354), 2240: (209, 420)}

def turbo(y,K):
    f1,f2=QPP[K]
    i=np.arange(K)
    tail=y[:,-4:].T.ravel()
    s,u=np.indices((8,2))
    d=u^(s>>1&1)^(s>>2)
    parity=1-2*(d^(s&1)^(s>>2))
    dest=(2*s+d)%8
    pred=dest.ravel().argsort().reshape(8,2)
    feedback=np.zeros(K)
    alpha=np.full((K+4,8),-1e12)
    alpha[0,0]=0
    bits=np.zeros(K,dtype='u1')
    for step in range(16):
        c=step%2
        order=(f1*i+f2*i*i)%K if c else i
        x=np.r_[(y[0,:K]+feedback)[order],tail[6*c:6*c+6:2]]
        z=np.r_[y[1+c,:K],tail[6*c+1:6*c+6:2]]
        cost=x[:,None,None]*(1-2*u)+z[:,None,None]*parity
        edges=cost.reshape(-1,16)[:,pred]
        for j in range(K+3):
            alpha[j+1]=(alpha[j][pred//2]+edges[j]).max(1)
        beta=np.empty_like(alpha)
        beta[-1]=alpha[0]
        for j in range(K+2,-1,-1):
            beta[j]=(cost[j]+beta[j+1][dest]).max(1)
        val=(alpha[:K,:,None]+cost[:K]+beta[1:K+1,dest]).max(1)
        diff=val[:,0]-val[:,1]
        bits[order]=diff<0
        if bits.any() and not checkcrc(bits):return np.packbits(bits).tobytes()
        feedback[order]=.72*(.5*diff-x[:K])
