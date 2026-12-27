"""Offline GFSK dry run. No RF output or packet upload. Requires NumPy."""
import argparse
from pathlib import Path
import hashlib,json,time
import numpy as np

BASE=Path(__file__).resolve().parent/'results'
def read_iq(data):
    a=np.frombuffer(data,'<i2').astype(float).reshape(-1,2)
    return a[:,0]+1j*a[:,1]

def capture(port):
    import serial
    with serial.Serial(port,115200,timeout=3,write_timeout=3) as s:
        time.sleep(.45)
        s.reset_input_buffer()
        def expect(prefix):
            until=time.monotonic()+12
            while time.monotonic()<until:
                line=s.readline().strip()
                if line.startswith(prefix):return line
                if line.startswith(b'ERR'):raise IOError(line)
            raise IOError('No NanoIQ response for '+prefix.decode())
        try:
            s.write(b'stop\n')
            expect(b'IDLE')
            s.write(b'model\n')
            line=expect(b'MODEL 16000000 14464 SC16LE USB_ONLY ')
            data=s.read(14464*4)
            if len(data)!=14464*4 or s.readline().strip()!=b'END':
                raise IOError('Incomplete USB test vector')
            return data,int(line.split()[-1])
        finally:
            s.write(b'mib\n')

def corr(x,y):
    return float(abs(np.vdot(x,y))/(np.linalg.norm(x)*np.linalg.norm(y)))

def evm(x,y):
    return round(float(100*np.sqrt(max(0.,1-corr(x,y)**2))),4)

def recover(samples,reference,roots):
    # Select only the occupied PRACH tones. The detector searches all
    # sequence shifts of each root, without access to the winning path.
    bins=np.arange(-419,420)
    freq=np.fft.fft(samples)
    received=freq[bins%len(freq)]
    occupied=float(np.linalg.norm(received)**2/np.linalg.norm(freq)**2)
    def unit(x):return x/np.linalg.norm(x)
    # DFT of a length-839 sequence shift is a linear phase change.
    def detect(y):
        cc=np.abs(np.fft.ifft(unit(y)*reference.conj(),axis=1))*839
        i,k=np.unravel_index(cc.argmax(),cc.shape)
        return int(roots[i]),int(k),float(cc[i,k])
    rid,shift,top=detect(received)
    rng=np.random.default_rng(32840)
    levels=[-18,-16,-14,-12,-9]
    hits={v:0 for v in levels}
    false_alarms=0
    trials=128
    snr=-9.
    threshold=.20
    # Same composite signal power, with noise measured over the 839 bins.
    # Test one uniformly distributed cyclic shift and common phase per trial.
    for _ in range(trials):
        k=int(rng.integers(839))
        phase=np.exp(1j*rng.uniform(-np.pi,np.pi)-2j*np.pi*np.arange(839)*k/839)
        noise=(rng.standard_normal(839)+1j*rng.standard_normal(839))/np.sqrt(2*839)
        for level in levels:
            r,q,c=detect(unit(received)*phase+noise*10**(-level/20))
            hits[level]+=int(r==129 and q==k and c>threshold)
        false_alarms+=int(detect(noise)[2]>threshold)
    offsets=[]
    for hz in (0,250,500,750,1000,1250,2500):
        # Residual frequency error with no correction or frequency search.
        shifted=samples*np.exp(2j*np.pi*hz*np.arange(len(samples))/16e6)
        v=np.fft.fft(shifted)[bins%len(samples)]
        r,q,c=detect(v)
        offsets.append(dict(hz=hz,winner=r,shift=q,correlation=round(c,4),
                            correct=bool(r==129 and q==0 and c>threshold)))
    return dict(frequency_trials=offsets,root=rid,shift=shift,correlation=round(top,5),power_in_839_bins_pct=round(100*occupied,3),
                noise_sweep=hits,noisy_matches=hits[-9],noise_only_matches=false_alarms,trials=trials,snr_db=snr,threshold=threshold)

def evaluate(data):
    raw=(BASE/'prach.iq').read_bytes()
    assert hashlib.sha256(raw).hexdigest()==json.loads((BASE/'prach.json').read_text())['sha256']
    ideal=read_iq(raw)[198:1734]
    # Interpolate the digital reference independently with an FFT.
    refspec=np.fft.fft(ideal)
    x=np.fft.ifft(np.r_[refspec[:768],np.zeros(12800-1536),refspec[768:]])*12800/1536
    y=read_iq(data)
    assert len(y)==14464
    partial=y[1664:]
    # Independent check of the computed pulse shapes. Infer signs at the
    # middle of each symbol. Integrate a longer Gaussian impulse response.
    diff=np.angle(y[1:]*y[:-1].conj())
    signs=np.sign(diff[4::8])
    t=np.arange(-32,33)/8
    h=np.exp(-2*np.pi**2*.25*t*t/np.log(2.))
    h/=h.sum()
    # Trapezoidal approximation using values symmetric about bit edges.
    rate=np.repeat(signs,8)
    rate=(np.convolve(np.pad(rate,32,mode='edge'),h,'valid'))
    phase=np.r_[0,np.cumsum(rate[:-1])]*np.pi/16
    check=evm(y[32:-32],np.exp(1j*phase[32:-32]))
    assert check<1.5 and np.max(abs(abs(y)-16000))<1
    roots=[129,710,140,699,120,719,210,629]
    n=np.arange(839,dtype=float)
    # No samples from the candidate are used to build the reference bank.
    bank=np.stack([np.fft.fft(np.exp(-1j*np.pi*u*n*(n+1)/839))/839 for u in roots])
    a=recover(x,bank,roots)
    b=recover(partial,bank,roots)
    from radio_check import compare
    old=compare(return_wave=True)
    earlier=recover(old,bank,roots)
    earlier['waveform_error_pct']=evm(x,old)
    assert a['root']==129 and a['shift']==0 and a['correlation']>.9999
    assert a['noisy_matches']==a['trials'] and a['noise_only_matches']==0
    return dict(test='Digital model only. No RF transmission.',roots=roots,shifts_per_root=839,
        body_samples=len(partial),model_sample_rate=16000000,
        model_sha256=hashlib.sha256(data).hexdigest(),pulse_crosscheck_error_pct=check,
        waveform_error_pct=evm(x,partial),earlier=earlier,ideal=a,approximation=b,
        assumptions='Nominal BT 0.5 and h 0.5. Known symbol rate, carrier and useful interval. No real packet framing or hardware impairments. Synthetic noise only.')

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    g=parser.add_mutually_exclusive_group()
    g.add_argument('--port',help='run the non-radiating computation on a connected NanoIQ')
    g.add_argument('--file',type=Path,default=BASE/'model.iq',help='analyse an existing dry run')
    a=parser.parse_args()
    if a.port:
        data,us=capture(a.port)
        (BASE/'model.iq').write_bytes(data)
        print('USB capture',len(data),'bytes, computation',us,'us',flush=True)
    else:data=a.file.read_bytes()
    report=evaluate(data)
    if a.port:
        report.update(port=a.port,computation_us=us)
        (BASE/'model.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
