"""Capture NanoIQ's USB-only PRACH test, or check a saved .iq file offline."""
import argparse
import hashlib
import json
import time
from pathlib import Path
import numpy as np

def verify(raw):
    if len(raw)!=7680:
        raise ValueError('Expected 1920 interleaved int16 I/Q pairs')
    iq=np.frombuffer(raw,dtype='<i2').astype(float).reshape(-1,2)
    v=iq[:,0]+1j*iq[:,1]
    # Independent reference: direct Zadoff-Chu equation and NumPy FFT.
    n=np.arange(839,dtype=float)
    x=np.exp(-1j*np.pi*129*n*(n+1)/839)
    occupied=np.arange(-419,420)%1536
    bins=np.zeros(1536,dtype=complex)
    bins[occupied]=np.fft.fft(x)
    body=np.fft.ifft(bins)*1536*12000/839
    ref=np.r_[body[-198:],body,np.zeros(186)]
    diff=v-ref
    evm=100*np.linalg.norm(diff)/np.linalg.norm(ref)
    prefix=np.array_equal(v[:198],v[1536:1734])
    padding=not np.any(v[1734:])
    spectrum=np.fft.fft(v[198:1734])
    out=dict(format=0,root=129,cyclic_shift=0,sample_rate_hz=1920000,
             samples=len(v),iq_format='int16 little-endian I,Q',cp_samples=198,
             body_samples=1536,zero_samples=186,spacing_hz=1250,
             active_bins=int(np.sum(abs(spectrum)>.5*abs(spectrum).max())),
             prefix_matches=prefix,guard_zero=padding,evm_percent=round(float(evm),7),
             peak_component=int(np.max(abs(iq))),sha256=hashlib.sha256(raw).hexdigest())
    out['passed']=bool(prefix and padding and evm<0.01 and out['active_bins']==839)
    return out

def capture(port):
    import serial
    with serial.Serial(port,115200,timeout=2,write_timeout=3) as s:
        time.sleep(.4)
        s.reset_input_buffer()
        def wait_for(prefix):
            end=time.monotonic()+8
            while time.monotonic()<end:
                line=s.readline().strip()
                if line.startswith(prefix):
                    return line
            raise IOError('No NanoIQ response for '+prefix.decode())
        try:
            s.write(b'stop\n')
            wait_for(b'IDLE')
            s.write(b'prach\n')
            hdr=wait_for(b'PRACH 0 129 1920000 1920 SC16LE USB_ONLY ')
            raw=s.read(7680)
            if s.readline().strip()!=b'END':
                raise IOError('Incomplete USB burst')
            return raw,int(hdr.split()[-1])
        finally:
            s.write(b'mib\n')

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--port',default='COM12')
    p.add_argument('--file',type=Path,help='verify an existing capture, without opening USB')
    args=p.parse_args()
    if args.file:
        report=verify(args.file.read_bytes())
    else:
        raw,elapsed=capture(args.port)
        report=verify(raw)
        report.update(device=args.port,generation_us=elapsed,transport='USB only',rf_transmitted=False)
        if report['passed']:
            folder=Path(__file__).resolve().parent/'results'
            folder.mkdir(exist_ok=True)
            (folder/'prach.iq').write_bytes(raw)
            (folder/'prach.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    if not report['passed']:raise SystemExit(1)

if __name__=='__main__':
    main()
