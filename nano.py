"""Nano 33 BLE receive experiment. Python 3, NumPy and pyserial."""
import argparse
from pathlib import Path
from lte_sync import verify
import time
import numpy as np
import serial

FS = 16_000_000
N = 16384

def connect(port):
    s = serial.Serial(port, 115200, timeout=3, write_timeout=2)
    time.sleep(.45)
    s.reset_input_buffer()
    s.write(b'?\n')
    end=time.monotonic()+4
    while time.monotonic()<end:
        if s.readline().startswith(b'NanoIQ 1'):
            return s
    s.close()
    raise IOError('No NanoIQ response. Check board, sketch and serial port.')

def scan(s):
    s.write(b'scan\n')
    rows = []
    for i in range(143):
        line = s.readline().decode().strip()
        if i == 0 and line == 'MHz,mean_dBm,peak_dBm':
            continue
        if line == 'END' and len(rows) == 141:
            return np.array(rows)
        if line.count(',') != 2:
            raise IOError('Sweep interrupted: '+line)
        rows.append(tuple(map(float,line.split(','))))
    raise IOError('Missing sweep terminator')

def capture(s,f):
    s.write(f'iq {f}\n'.encode())
    hdr = s.readline().decode().split()
    if len(hdr)!=5 or hdr[:3]!=['IQ',str(f),str(N)]:
        raise IOError('Unexpected reply: '+str(hdr))
    data = s.read(N*4)
    if len(data)!=N*4 or s.readline().strip()!=b'END':
        raise IOError(f'Incomplete data ({len(data)} bytes)')
    words = np.frombuffer(data,'<u4')
    if not words[-128:].any() or np.all(words==words[0]):
        raise IOError('Empty or constant DMA buffer')
    def signed(w):
        return ((w & 4095).astype(np.int16)^2048)-2048
    return signed(words)+1j*signed(words>>12),int(hdr[3]),int(hdr[4])

def spectrum(x):
    chunks=x.reshape(-1,512)
    return np.mean(abs(np.fft.fftshift(np.fft.fft(chunks*np.hanning(512)),axes=-1))**2,axis=0)

# 3GPP TS 36.211 6.11.1. Generate the useful part at 2 Ms/s.
RATE=FS//8
L=round(RATE/15000)
ROOTS=(25,29,34,38) # 38 checks a conjugated root 25. 29 and 34 form a pair.
def reference(u):
    k=np.r_[-31:0,1:32]
    n=k+31
    z=np.exp(-1j*np.pi*u*n*(n+1)/63)
    y=np.sum(z[:,None]*np.exp(2j*np.pi*15000/RATE*np.outer(k,np.arange(L))),axis=0)
    return y/np.linalg.norm(y)

# Frequency translation with a tapered 1.16 MHz passband and 8x decimation.
# Exclude edges to avoid matching the circular filter's wrap-around transient.
B=N//8
F=np.fft.fftfreq(B,1/RATE)
FILTER=np.clip((580000-abs(F))/90000,0,1)
REFS=np.array([reference(u) for u in ROOTS])
MATCH=np.fft.fft(REFS,B).conj()
def detect(x,if_hz,span=30000):
    spec=np.fft.fft(x-x.mean())
    best=(-1,)
    step=5 # FFT bins, 4.88 kHz
    base=round(if_hz*N/FS)
    extent=int(np.ceil(span*N/FS/step))
    for shift in range(-extent,extent+1):
        idx=base+shift*step
        sub=spec[(np.arange(-B//2,B//2)+idx)%N]
        sub=np.fft.ifftshift(sub)*FILTER
        bb=np.fft.ifft(sub)
        cs=np.r_[0.,np.cumsum(abs(bb)**2)]
        energy=cs[L:]-cs[:-L]
        corr=np.fft.ifft(sub*MATCH)
        scores=abs(corr[:,:len(energy)])**2/np.maximum(energy,1e-10)
        scores[:,:32]=0
        scores[:,-32:]=0
        root,pos=np.unravel_index(scores.argmax(),scores.shape)
        best=max(best,(float(scores[root,pos]),ROOTS[root],idx*FS/N,int(pos)*1e6/RATE))
    return best

def search(x):
    # Nominal IF is uncertain. Search both polarities and baseband.
    return max(detect(x,hz,50000) for hz in (-1000000,0,1000000))

def selftest():
    # Independent waveform synthesis via 3200-point IFFT at 48 MS/s.
    rng=np.random.default_rng(42)
    for u in (25,29,34):
        freq=np.zeros(3200,complex)
        for i in range(62):
            m=i if i<31 else i+1
            freq[m-31]=np.exp(-1j*np.pi*u*m*(m+1)/63)
        symbol=np.fft.ifft(freq)[::3]*3200/np.sqrt(62)
        for offset in (-1018000,8500,1023000):
            x=(rng.standard_normal(N)+1j*rng.standard_normal(N))*.7
            x[4157:4157+len(symbol)]+=symbol*np.exp(2j*np.pi*offset*np.arange(len(symbol))/FS)
            score,root,hz,us=search(x)
            if score<.4 or root!=u or abs(offset-hz)>3000 or abs(us-4157/16)>1:
                raise ValueError((u,offset,score,root,hz,us))
    noise=max(search(rng.standard_normal(N)+1j*rng.standard_normal(N))[0] for _ in range(10))
    if noise>=.35: raise ValueError('noise triggered')
    print('PASS: 9 synthetic LTE cases and 10 noise controls. Highest noise score %.3f'%noise)
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',default='COM12')
    commands=parser.add_subparsers(dest='command',required=True)
    commands.add_parser('test',help='synthetic offline detector tests')
    sweep=commands.add_parser('scan',help='2360-2500 MHz RSSI sweep')
    sweep.add_argument('-n',type=int,default=5,help='number of sweeps')
    sweep.add_argument('--csv',type=Path)
    iq=commands.add_parser('iq',help='record one .npy file of complex ADC samples')
    iq.add_argument('mhz',type=int)
    iq.add_argument('output',type=Path)
    pss=commands.add_parser('pss',help='listen for LTE primary sync')
    pss.add_argument('mhz',type=int,nargs='+')
    pss.add_argument('-n',type=int,default=20,help='bursts per frequency')
    pss.add_argument('--wide',action='store_true',help='search -1.3 to +1.3 MHz in each capture')
    lte=commands.add_parser('lte',help='check TDD PSS and SSS near a candidate carrier')
    lte.add_argument('--tune',type=int,default=2393,help='radio tuning in MHz')
    lte.add_argument('--offset',type=int,default=500000,help='digital IF in Hz')
    lte.add_argument('-n',type=int,default=30)
    replay=commands.add_parser('replay',help='wide search of one saved burst')
    replay.add_argument('file',type=Path)
    replay.add_argument('--offset',type=int,default=500000,help='digital IF for TDD check, Hz')
    args=parser.parse_args()
    if args.command in ('replay','lte') and abs(args.offset)>2000000:
        parser.error('Offset must be within +/- 2 MHz')
    if args.command=='lte' and not 2360<=args.tune<=2500:
        parser.error('Tuning range 2360-2500 MHz')
    if args.command=='test':
        return selftest()
    if args.command=='replay':
        x=np.load(args.file,allow_pickle=False)
        if x.shape!=(N,) or not np.iscomplexobj(x):
            parser.error('Expected one 16384-sample complex array')
        show(detect(x,0,1300000))
        check_lte(x, args.offset)
        return
    if getattr(args,'n',1)<1:
        parser.error('Choose a positive count')
    if args.command in ('iq','pss'):
        freqs=[args.mhz] if args.command=='iq' else args.mhz
        if any(not 2360<=f<=2500 for f in freqs):
            parser.error('Tuning range 2360-2500 MHz')
    if args.command=='iq' and args.output.suffix!='.npy':
        parser.error('Use a .npy file name')
    with connect(args.port) as s:
        if args.command=='scan':
            sweeps=np.stack([scan(s) for _ in range(args.n)])
            table=np.c_[sweeps[0,:,0],sweeps[:,:,1].mean(0),sweeps[:,:,2].max(0)]
            if args.csv:
                np.savetxt(args.csv,table,fmt='%i,%.2f,%i',header='MHz,mean_dBm,peak_dBm',comments='')
            print(' MHz   mean  peak (dBm)    peak from -105 dBm, 2 dB per bar')
            for f,mean,peak in table:
                print('%4d %6.1f %5d    %s'%(f,mean,peak,'|'*max(0,int((peak+105)/2))))
        elif args.command=='lte':
            counts={}
            print(f'Tune {args.tune} MHz, digital IF {args.offset:+} Hz. Listening for LTE TDD.')
            for i in range(args.n):
                time.sleep(np.random.uniform(0,.005))
                x,_,_=capture(s,args.tune)
                print(f'{i+1}/{args.n}',end='  ')
                pci=check_lte(x,args.offset)
                if pci is not None: counts[pci]=counts.get(pci,0)+1
            print('Joint matches by physical cell ID:',counts or 'none')
        elif args.command=='iq':
            x,us,count=capture(s,args.mhz)
            with args.output.open('xb') as h:
                np.save(h,x.astype(np.complex64))
            print(f'{len(x)} IQ pairs saved. Trigger to end {us} us, DMA amount {count}.')
        else:
            for f in freqs:
                hits=0
                for i in range(args.n):
                    time.sleep(np.random.uniform(0,.005))
                    x,_,_=capture(s,f)
                    result=detect(x,0,1300000) if args.wide else search(x)
                    hits+=int(result[0]>=.35)
                    print(f'{f} MHz {i+1}/{args.n}',end='  ')
                    show(result)
                print(f'{hits} candidate(s) at tune setting {f} MHz. A match alone cannot confirm LTE.')

def check_lte(x,offset):
    result=detect(x,offset,12000)
    score,root,hz,us=result
    print(f'PSS {score:.3f}',end=' ')
    if score<.35 or root==38:
        print('no primary match',flush=True)
        return
    v=verify(x,root,hz,us)
    if v is None:
        print('SSS outside burst',flush=True)
        return
    pci,sf,sss=v
    print(f'root {root} at {us:.1f} us, IF {hz:+.0f} Hz, SSS {sss:.3f}',end=' ')
    if sss<.25:
        print('weak secondary, inconclusive',flush=True)
        return
    print(f'PCI {pci}, SSS subframe {sf}',flush=True)
    return pci

def show(result):
    score,root,hz,us=result
    label='candidate' if score>=.35 else 'below threshold'
    print(f'{score:.3f}  template {root}  IF {hz:+.0f} Hz  {us:.1f} us  {label}',flush=True)

if __name__=='__main__':
    try:
        main()
    except (OSError,ValueError) as e:
        raise SystemExit(str(e))
