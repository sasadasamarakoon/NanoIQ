"""Send one wired 115200 8N1 I/Q capture on Nano 33 BLE D1 (RX, P1.10)."""
import argparse
from pathlib import Path
import hashlib,json,re,time
import serial
from verify_prach import verify

def run():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',default='COM12')
    parser.add_argument('--send-once',action='store_true',
        help='D1 is free or wired to a high-impedance 3.3 V input. Send one burst.')
    args=parser.parse_args()
    if not args.send_once:
        parser.error('Confirm the wiring before requesting --send-once')
    folder=Path(__file__).resolve().parent/'results'
    expected=(folder/'prach.iq').read_bytes()
    if not verify(expected)['passed']:
        raise ValueError('The reference capture failed verification')
    with serial.Serial(args.port,115200,timeout=3,write_timeout=2) as s:
        time.sleep(.45)
        s.reset_input_buffer()
        def expect(prefix):
            end=time.monotonic()+8
            while time.monotonic()<end:
                line=s.readline().strip()
                if line.startswith(prefix):return line
            raise IOError('No answer to '+prefix.decode())
        try:
            s.write(b'stop\n')
            expect(b'IDLE')
            s.write(b'pin1\n')
            header=expect(b'PIN1 ').decode()
            print(header,flush=True)
            if 'ERR ' in header:raise IOError(header)
            stats={key:int(v) for key,v in re.findall(r'([A-Z]+)=(\d+)',header)}
            observed=s.read(len(expected)) if stats['MATCH'] else b''
            if s.readline().strip()!=b'END':raise IOError('Truncated USB readback')
            report=dict(device=args.port,pin='D1 (RX / P1.10)',baud=115200,framing='8N1',
                  voltage=3.3,transport='wired UART',rf_transmitted=False,
                  tx_bytes=stats['TX'],rx_bytes=stats['RX'],duration_us=stats['US'],
                  uart_errors=stats['ERR'],tx_complete=bool(stats['DONE']),
                  same_pin_match=bool(stats['MATCH']),reference_match=observed==expected)
            if observed:
                report['readback_sha256']=hashlib.sha256(observed).hexdigest()
                report['waveform_check']=verify(observed)['passed']
                (folder/'d1-readback.iq').write_bytes(observed)
            (folder/'d1-test.json').write_text(json.dumps(report,indent=2)+'\n')
            if not report['reference_match']:raise IOError('Pin readback did not match the archived I/Q samples')
            print('Verified the same-pin readback against the archived PRACH sample file.')
        finally:
            s.write(b'mib\n')
if __name__=='__main__':run()
