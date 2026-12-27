"""Send an archived IQ burst to the Nano, check its reply and restore live RX."""
from pathlib import Path
import argparse
import time
import numpy as np
import serial

def run():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',default='COM12')
    args=parser.parse_args()
    x=np.load(Path(__file__).parent/'results'/'mib-example.npy',allow_pickle=False)
    words=(x.real.astype('<u4')&4095) | ((x.imag.astype('<u4')&4095)<<12)
    with serial.Serial(args.port,115200,timeout=3,write_timeout=5) as s:
        time.sleep(.45)
        s.reset_input_buffer()
        def command(text,prefix):
            s.write(text+b'\n')
            end=time.monotonic()+5
            while time.monotonic()<end:
                if s.readline().strip().startswith(prefix):
                    return
            raise IOError('Missing response to '+text.decode())
        command(b'stop',b'IDLE')
        try:
            for data,expected in [(words.tobytes(),b'MIB=8AFC00 CRC=AA37 PASS'),(bytes(65536),b'no valid MIB')]:
                command(b'replay',b'READY 65536')
                s.write(data)
                reply=s.readline().strip()
                print(reply.decode())
                if data==words.tobytes() and b'NEAR PCI=46 MIB=8AFC00 CRC=AA37 PASS SFN=766' not in reply:
                    raise ValueError('Second cell was not recovered')
                if expected not in reply:
                    raise ValueError('Onboard test failed')
        finally:
            s.write(b'mib\n')
        print('Both checks passed. Live reception resumed.')

if __name__=='__main__':
    run()
