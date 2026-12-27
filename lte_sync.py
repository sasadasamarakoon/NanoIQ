"""LTE TDD normal cyclic prefix synchronization, 3GPP TS 36.211 section 6.11."""
from functools import lru_cache
import numpy as np

def sequence(taps):
    x=[0,0,0,0,1]
    for i in range(26):
        x.append(sum(x[i+t] for t in taps)%2)
    return 1-2*np.array(x)

@lru_cache(None)
def secondary(nid2):
    s=sequence([2,0])
    c=sequence([3,0])
    z=sequence([4,2,1,0])
    n=np.arange(31)
    bank=np.empty((336,62))
    for nid1 in range(168):
        q0=nid1//30
        q=(nid1+q0*(q0+1)//2)//30
        m=nid1+q*(q+1)//2
        m0=m%31
        m1=(m0+m//31+1)%31
        for half,(a,b) in enumerate([(m0,m1),(m1,m0)]):
            bank[2*nid1+half,::2]=s[(n+a)%31]*c[(n+nid2)%31]
            bank[2*nid1+half,1::2]=s[(n+b)%31]*c[(n+nid2+3)%31]*z[(n+a%8)%31]
    return bank

def verify(x,root,hz,us):
    if root==38: return None
    nid2=(25,29,34).index(root)
    carriers=np.r_[-31:0,1:32]
    n=carriers+31
    z=np.exp(-1j*np.pi*root*n*(n+1)/63)
    # Useful symbol starts 6592 LTE reference ticks apart in TDD, normal CP.
    p=round(us*16)
    s=p-round(6592*16/30.72)
    if s<0 or p+1067>len(x):return None
    mix=np.exp(-2j*np.pi*(hz+15000*carriers[:,None])*np.arange(1067)/16e6)
    x=x-x.mean()
    h=(mix@x[p:p+1067])*z.conj()
    y=mix@x[s:s+1067]
    bank=secondary(nid2)
    scores=abs(bank@(y*h.conj()))**2/max(1e-12,np.sum(abs(h)**2)*np.sum(abs(y)**2))
    idx=int(scores.argmax())
    return 3*(idx//2)+nid2, 5*(idx%2), round(float(scores[idx]),4)
