"""Receive LTE TDD broadcast information from NanoIQ bursts, normal CP."""
import numpy as np
from functools import lru_cache
import nano
from lte_sync import secondary

K=np.r_[-36:0,1:37]
@lru_cache(None)
def gold(init,size):
    a=[1]+[0]*30
    b=[(init>>i)&1 for i in range(31)]
    for i in range(1600+size-31):
        a.append(a[i]^a[i+3])
        b.append(b[i]^b[i+1]^b[i+2]^b[i+3])
    return 1-2*(np.array(a[1600:])^np.array(b[1600:]))

@lru_cache(None)
def sss_match(pci):
    d=secondary(pci%3)[2*(pci//3)]
    tones=np.r_[-31:0,1:32]
    ref=d@np.exp(2j*np.pi*15000/nano.RATE*np.outer(tones,np.arange(nano.L)))
    return np.fft.fft(ref/np.linalg.norm(ref),nano.B).conj()

def locate(x,pci,offset):
    spec=np.fft.fft(x-x.mean())
    best=(-1,)
    for hz in offset+np.arange(-6000,6001,2000):
        idx=round(hz*len(x)/nano.FS)
        sub=spec[(np.arange(-nano.B//2,nano.B//2)+idx)%len(x)]
        sub=np.fft.ifftshift(sub)*nano.FILTER
        bb=np.fft.ifft(sub)
        cs=np.r_[0.,np.cumsum(abs(bb)**2)]
        energy=cs[nano.L:]-cs[:-nano.L]
        corr=np.fft.ifft(sub*sss_match(pci))
        scores=abs(corr[:len(energy)])**2/np.maximum(energy,1e-10)
        scores[:864]=0
        scores[-16:]=0
        pos=int(scores.argmax())
        best=max(best,(float(scores[pos]),pos*8,idx*nano.FS/len(x)))
    return best

def grid(x,pos,hz):
    # Slot 1, remove the CP. Take the FFT slightly early to tolerate timing error.
    base=pos-6*2192/1.92-16
    starts=base+np.arange(7)*2192/1.92
    t=np.rint(starts).astype(int)
    indices=t[:,None]+np.arange(1067)
    y=(x-x.mean())[indices]*np.exp(-2j*np.pi*hz*indices/16e6)
    return np.fft.fft(y,3200,axis=1)[:,3*K]*np.exp(2j*np.pi*(starts-t)[:,None]*K*15000/16e6)/1067

def pilots(g,pci,l,port):
    init=1024*(7*(1+1)+l+1)*(2*pci+1)+2*pci+1
    c=gold(init,440)[208:232]
    ref=(c[::2]+1j*c[1::2])/np.sqrt(2)
    v={0:[0,3],1:[3,0],4:[3,0]}[l][port%2]
    idx=np.arange((v+pci)%6,72,6)
    return idx,g[l,idx]*ref.conj()

def channel(g,pci):
    # Use both reference symbols to track residual phase and smooth pilots.
    h=[]
    for port in (0,1):
        for l in (0,4):
            idx,v=pilots(g,pci,l,port)
            v*=np.exp(2j*np.pi*K[idx]*.015)
            h.append(np.interp(K,K[idx],v))
    a,b=np.array(h).reshape(2,2,72).transpose(1,0,2)
    phase=np.angle(np.vdot(a,b))
    h=(a+b*np.exp(-1j*phase))/2
    h=np.array([np.convolve(np.pad(row,(3,3),mode='edge'),np.ones(7)/7,'valid') for row in h])
    return h*np.exp(-2j*np.pi*K*.015),phase

def equalize(g,pci,h,phase,ports):
    out=[]
    for l in range(4):
        sel=(np.arange(72)%3!=pci%3) if l<2 else np.ones(72,bool)
        y=g[l,sel]*np.exp(-1j*l*phase/4)
        a,b=h[:,sel]
        if ports==1:
            out.extend(a.conj()*y)
        else:
            u,v=y[::2],y[1::2]
            d0=a[::2].conj()*u+b[1::2]*v.conj()
            d1=a[1::2].conj()*v-b[::2]*u.conj()
            out.extend(np.stack([d0,d1],axis=1).ravel())
    return np.array(out,dtype=np.complex128).view(np.float64)

# TS 36.212 convolutional-code sub-block permutation, skipping 24 dummy bits.
P=[1,17,9,25,5,21,13,29,3,19,11,27,7,23,15,31,0,16,8,24,4,20,12,28,2,18,10,26,6,22,14,30]
ORDER=(np.arange(64).reshape(2,32)[:,P].T.ravel()-24)
ORDER=ORDER[ORDER>=0]
# State low bit is the newest information bit.
GEN=np.array([[1-2*(bin(i&p).count('1')%2) for p in (109,79,87)] for i in range(128)])
ST=np.arange(64)
PRE=np.stack([ST>>1,(ST>>1)+32])
def decode(soft,pci):
    llr=(gold(pci,1920).reshape(4,480)*soft).reshape(4,4,3,40).sum(1)
    deint=np.empty_like(llr)
    deint[:,:,ORDER]=llr
    metric=(deint.transpose(0,2,1)@GEN.T).transpose(1,0,2).reshape(40,4,2,64)
    # Circular Viterbi, trace the middle copy and require equal end states.
    cost=np.zeros((4,64))
    paths=[]
    for i in range(120):
        scores=cost[:,PRE]+metric[i%40]
        cost=scores.max(axis=1)
        paths.append(scores.argmax(axis=1))
    idx=cost.argmax(axis=1)
    rows=np.arange(4)
    states=[idx]
    for choice in paths[::-1]:
        idx=(idx>>1)+32*choice[rows,idx]
        states.append(idx)
    return (np.array(states[40:80])[::-1].T&1),states[40]==states[80]

def integer(bits):
    return int(''.join(map(str,bits)),2)

def crc(bits):
    r=0
    for b in bits:
        high=(r>>15)^int(b)
        r=((r<<1)&65535)^(0x1021 if high else 0)
    return r

def unpack(bits,quarter,ports):
    mask={1:0,2:0xffff}[ports]
    check=integer(bits[24:])^mask
    if crc(bits[:24])!=check:
        return None
    bw=integer(bits[:3])
    if bw>=6:
        return None
    return dict(payload=f'{integer(bits[:24]):06X}',crc16=f'{check:04X}',
                bandwidth_MHz=(1.4,3,5,10,15,20)[bw],
                resource_blocks=(6,15,25,50,75,100)[bw],ports=ports,
                phich_duration=('normal','extended')[int(bits[3])],
                phich_Ng=('1/6','1/2','1','2')[integer(bits[4:6])],
                sfn=integer(bits[6:14])*4+quarter)

def decode_burst(x,pci=47,offset=500000):
    if x.shape!=(nano.N,) or not np.iscomplexobj(x) or not np.isfinite(x).all():
        raise ValueError('Expected one finite complex NanoIQ burst')
    score,pos,hz=locate(x,pci,offset)
    if score<.30:
        return score,None
    g=grid(x,pos,hz)
    h,phase=channel(g,pci)
    matches=[]
    for ports in (2,1):
        bits,closed=decode(equalize(g,pci,h,phase,ports),pci)
        for q,b in enumerate(bits):
            if closed[q]:
                fields=unpack(b,q,ports)
                if fields:
                    matches.append(fields)
    return score,matches[0] if len(matches)==1 else None

def show(fields,pci):
    print(f"PCI {pci} | MIB {fields['payload']} | CRC-16 {fields['crc16']} PASS (unmasked)")
    print(f"Downlink {fields['bandwidth_MHz']} MHz | {fields['resource_blocks']} RB | "
          f"{fields['ports']} antenna ports | SFN {fields['sfn']}")
    print(f"PHICH duration {fields['phich_duration']} | Ng = {fields['phich_Ng']}",flush=True)

def main():
    import argparse
    import time
    from pathlib import Path
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--replay',type=Path,help='saved .npy burst instead of USB')
    parser.add_argument('--port',default='COM12')
    parser.add_argument('--pci',type=int,default=47)
    parser.add_argument('--tune',type=int,default=2393,help='radio tune setting in MHz')
    parser.add_argument('--offset',type=int,default=500000,help='digital IF in Hz')
    parser.add_argument('-n',type=int,default=240,help='maximum live attempts')
    parser.add_argument('--hits',type=int,default=2,help='stop after this many good frames')
    args=parser.parse_args()
    if not (0<=args.pci<=503 and 2360<=args.tune<=2500 and abs(args.offset)<=2000000
            and args.n>0 and args.hits>0):
        parser.error('Check PCI, tune, offset or counts')
    if args.replay:
        score,info=decode_burst(np.load(args.replay,allow_pickle=False),args.pci,args.offset)
        if not info:
            raise SystemExit('No CRC-valid MIB in this burst at these settings')
        show(info,args.pci)
        return
    print(f'Listening on {args.port} for LTE TDD PCI {args.pci}. Press Ctrl+C to stop.',flush=True)
    hits=0
    with nano.connect(args.port) as s:
        for i in range(1,args.n+1):
            time.sleep(np.random.uniform(0,.010))
            x,_,_=nano.capture(s,args.tune)
            score,info=decode_burst(x,args.pci,args.offset)
            if info:
                print(f'Burst {i}, secondary sync {score:.3f}')
                show(info,args.pci)
                hits+=1
                if hits>=args.hits: break
            elif i%25==0:
                print(f'{i} bursts, {hits} valid. Listening...',flush=True)
    print(f'{hits} CRC-valid MIB(s) from {i} bursts.')
    if hits==0: raise SystemExit('No confirmed result. Check reception and tuning, or replay the saved burst.')

if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError) as e:
        raise SystemExit(str(e))
    except KeyboardInterrupt:
        print('Stopped.')
