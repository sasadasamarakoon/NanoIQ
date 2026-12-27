# Optional text-only monitor for standalone firmware. No I/Q processing.
import argparse
import serial
import time

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--port',default='COM12')
    parser.add_argument('--count',type=int,default=0,help='stop showing after N hits')
    args=parser.parse_args()
    with serial.Serial(args.port,115200,timeout=1,write_timeout=2) as s:
        time.sleep(.4)
        s.reset_input_buffer()
        s.write(b'mib\n')
        print('Showing onboard results. Ctrl+C closes the monitor. The board keeps listening.')
        seen=0
        while not args.count or seen<args.count:
            text=s.readline().decode('ascii','replace').strip()
            if text:
                print(text,flush=True)
                if text.startswith('LIVE '): seen+=1

if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        raise SystemExit(str(error))
