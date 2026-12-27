"""Loopback-only USB monitor for the standalone NanoIQ firmware."""
import argparse
from copy import deepcopy
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading
import time
import urllib.request
import webbrowser
import serial
from serial.tools import list_ports

ROOT=Path(__file__).resolve().parent
HOST='127.0.0.1'
PORT=8748
URL=f'http://{HOST}:{PORT}'
lock=threading.RLock()
history=deque(maxlen=5000)
state=dict(phase='offline',message='',device='',ports=[],sweep=[],swept=0,
           network=None,cells={},focus={},search=None,auto=False,sib_capable=False,attempts=0,
           total=0,bursts=0,started=0,last=0,revision=0)
def initial_si():
    return dict(stage='Waiting for frame timing',windows=0,grants=0,result=None,schedule='Recorded SIB1',cursor=0)
state['sib2']=initial_si()
target=''
request_scan=False
heartbeat=time.monotonic()
frame=re.compile(r'LIVE PCI=(\d+) MIB=([0-9A-F]{6}) CRC=([0-9A-F]{4}) PASS MHz=([\d.]+) RB=(\d+) ports=(\d+) SFN=(\d+) PHICH=(normal|extended) Ng=([12/6]+) score=(\d+)/1000 us=(\d+)')
keys='pci mib crc bw rb ports sfn phich ng score us'.split()
si=re.compile(r'SIB1 PCI=(\d{1,3}) MCC=([0-9]{3}) MNC=([0-9]{2,3}) CRC24A=([0-9A-F]{6}) PASS combined=([1-9]|1[0-4])(?: F=(\d{5}))?')
report=re.compile(r'CELL F=(\d{5}) PCI=(\d{1,3}) KIND=(MIB|SYNC|NEAR) SCORE=(\d+) SFN=(\d+) BW=([0-5]) PORTS=([012])')
search=re.compile(r'SEARCH F=(\d{5}) INDEX=(\d+) TOTAL=(\d+)')
probe=re.compile(r'PROBE PCI=(46|188) STATE=(START|RX|END|PASS) USED=(\d+) CLEAN=(\d+) DELTA=([0246])')
miss=re.compile(r'MISS F=(\d{5}) PCI=(\d{1,3})')
# Brand lookup only. https://en.wikipedia.org/wiki/Mobile_network_codes_in_ITU_region_4xx_(Asia)
operators={'413-11':'Dialog','413-02':'Dialog','413-01':'SLT-Mobitel','413-12':'SLT-Mobitel','413-08':'Hutch'}

def observe(freq,pci,at,bw=None,ports=0):
    key=f'{freq}:{pci}'
    entry=state['cells'].setdefault(key,dict(freq=int(freq)/10,pci=int(pci),hits=0,mibs=0,networks={},misses=0))
    entry.update(at=at,hits=entry['hits']+1)
    if bw is not None:
        entry.update(bw=bw,ports=int(ports),mibs=entry['mibs']+1,verified=at)
    return entry

def devices():
    return sorted(p.device for p in list_ports.comports()
                  if p.vid in (0x2341,0x2a03) and p.pid==0x805a)

def change(**kwargs):
    with lock:
        state.update(kwargs)

def handle(line):
    match=frame.fullmatch(line)
    network=si.fullmatch(line)
    moment=time.time()
    with lock:
        if m:=probe.fullmatch(line):
            pci,stage,used,clean,delta=m.groups()
            info=state['focus'].setdefault(pci,dict(rounds=0,bursts=0,clean=0,used=0,removed=0,passed=0,confirm={}))
            if stage=='START':
                info.update(rounds=info['rounds']+1,used=0,removed=0)
            info['bursts']+=max(0,int(used)-info['used'])
            info['clean']+=max(0,int(clean)-info['removed'])
            info.update(stage=stage,at=moment,used=int(used),removed=int(clean),delta=int(delta))
            if stage=='PASS':info['passed']+=1
        elif m:=search.fullmatch(line):
            freq,index,total=map(int,m.groups())
            state['search']=dict(freq=freq/10,index=index,total=total)
        elif m:=report.fullmatch(line):
            freq,pci,kind,score,sfn,bw,ports=m.groups()
            if int(pci)>503 or not 23600<=int(freq)<24000:return False
            width=None if kind=='SYNC' else ('1.4','3','5','10','15','20')[int(bw)]
            observe(freq,pci,moment,width,ports)
        elif network:
            pci,mcc,mnc,crc,combined,freq=network.groups()
            freq=freq or '23925'
            cell=state['cells'].get(freq+':'+pci)
            plmn=mcc+'-'+mnc
            if not cell or not cell['mibs']:
                # Without a standalone MIB require matching PLMNs from two
                # separately captured, CRC-verified SIB1 combining windows.
                info=state['focus'].get(pci) if freq=='23925' else None
                if not info or info['stage']!='PASS' or moment-info['at']>2:return False
                previous=info['confirm'].get(plmn,0)
                info['confirm'][plmn]=info['rounds']
                if not previous or previous==info['rounds']:return True
                cell=observe(freq,pci,moment)
            net=dict(pci=pci,mcc=mcc,mnc=mnc,plmn=plmn,crc=crc,combined=int(combined),at=moment,
                     name=operators.get(plmn,'Unknown operator'),country='Sri Lanka' if mcc=='413' else '')
            cell['networks'][plmn]=net
            if (freq,pci)==('23925','47'):
                if not state['network'] or state['network']['crc']!=crc:state['attempts']+=1
                if not state['network'] or state['network']['plmn']==plmn:state['network']=net
        elif m:=miss.fullmatch(line):
            key=':'.join(m.groups())
            cell=state['cells'].get(key)
            if cell:cell['misses']+=1
            if key=='23925:47':state['attempts']+=1
        elif line=='SIB1 waiting':
            state['attempts']+=1
        elif match:
            item=dict(zip(keys,match.groups()))
            observe('23925',item['pci'],moment,item['bw'],item['ports'])
            state['total']+=1
            item.update(at=moment,id=state['total'])
            history.appendleft(item)
            state['revision']+=1
        elif line.startswith('RX bursts='):
            state['bursts']=int(line.split()[1].split('=')[1])
        elif line.startswith('ERR'):
            raise IOError(line)
        else:
            return False
        state['last']=moment
        return True

def listen(s):
    s.write(b'mib\n')
    end=time.monotonic()+3
    while time.monotonic()<end:
        line=s.readline().strip()
        if line.startswith(b'NanoIQ onboard LTE RX'):
            change(phase='live',last=time.time(),bursts=0,message='',sib_capable=b'SIB1' in line,auto=b'AUTO' in line,targeting=b'FOCUS' in line)
            return
    raise IOError('No onboard decoder response. Check the NanoIQ firmware.')

def sweep(s):
    change(phase='scanning',message='')
    runs=[]
    try:
        for _ in range(7):
            s.write(b'scan\n')
            rows=[]
            until=time.monotonic()+4
            while time.monotonic()<until:
                line=s.readline().decode('ascii','replace').strip()
                if line=='END': break
                if handle(line) or line=='MHz,mean_dBm,peak_dBm': continue
                if line.count(',')==2:
                    f,m,p=line.split(',')
                    rows.append((int(f),float(m),int(p)))
            if [r[0] for r in rows]!=list(range(2360,2501)):
                raise IOError('Incomplete spectrum sweep. Try again.')
            runs.append(rows)
        result=[[col[0][0],round(sum(r[1] for r in col)/len(col),1),
                 max(r[2] for r in col)] for col in zip(*runs)]
        change(sweep=result,swept=time.time())
    finally:
        listen(s)


def update_si(**fields):
    with lock:
        si=dict(state['sib2'])
        if 'grant' in fields:si['grants']+=1
        si.update(fields)
        state['sib2']=si

def collect_si(s,dev):
    import sib2
    si=state['sib2']
    def cancel():
        return target!=dev or request_scan
    old=s.timeout
    try:
        s.timeout=2
        s.write(b'stop\n')
        end=time.monotonic()+5
        while s.readline().strip()!=b'IDLE':
            if time.monotonic()>end:raise ValueError('No timing response')
        slots=[i for i in range(40) if i%10 in (0,3,4,8,9) or i%20==15]
        for j in range(3):
            if cancel():return
            k=(si['cursor']+j)%len(slots)
            sub=slots[k]
            result=sib2.capture(s,sub,update_si,cancel)
            if cancel():return
            update_si(cursor=(k+1)%len(slots),windows=si['windows']+j+1)
            if result:
                update_si(result=result,stage='CRC-24A passed')
                return
        update_si(stage='Waiting for next frame lock')
    finally:
        s.timeout=old
        listen(s)

def worker():
    global target,request_scan
    while True:
        try:
            ports=devices()
            change(ports=ports)
            with lock:
                dev=target
            if not dev:
                change(phase='offline',device='')
                time.sleep(.6)
                continue
            if dev not in ports: raise IOError('Nano disconnected. Check its USB cable.')
            change(phase='connecting',device=dev,message='')
            with serial.Serial(dev,115200,timeout=.35,write_timeout=1) as s:
                time.sleep(.35)
                s.reset_input_buffer()
                listen(s)
                with lock:
                    history.clear()
                    state.update(sib2=initial_si(),started=time.time(),total=0,swept=0,sweep=[],network=None,cells={},focus={},search=None,attempts=0,revision=state['revision']+1)
                next_si=0
                first=True
                while True:
                    with lock:
                        if target!=dev: break
                        scan=request_scan
                        request_scan=False
                    if scan:
                        sweep(s)
                        continue
                    line=s.readline().decode('ascii','replace').strip()
                    if line: handle(line)
                    if line.startswith('BCCH1 '):
                        try:
                            import sib2
                            name,m=sib2.asn(bytes.fromhex(line.split()[1]))
                            if name=='systemInformationBlockType1':
                                period=m['schedulingInfoList'][0]['si-Periodicity']
                                win=m['si-WindowLength']
                                cfg=m['tdd-Config']['subframeAssignment']
                                if (period,win,cfg)==('rf16','ms40','sa2'):
                                    update_si(schedule='Live SIB1',tag=m['systemInfoValueTag'])
                                else:
                                    update_si(schedule=f'{period} {win} {cfg}',stage='Unsupported schedule',result=None)
                                    next_si=float('inf')
                        except Exception as e:update_si(stage=str(e)[:90])
                    if frame.fullmatch(line) and 'RB=75 ports=2' in line and time.time()>next_si:
                        if first:
                            first=False
                            update_si(stage='Checking live SIB1')
                        else:
                            try:collect_si(s,dev)
                            except Exception as e:update_si(stage='Retry pending | '+str(e)[:90])
                            next_si=time.time()+(180 if state['sib2']['result'] else 12)
                    if time.time()-state['last']>35:
                        raise IOError('The board stopped reporting. Reconnect to resume.')
        except (OSError,ValueError) as exc:
            with lock:
                target=''
                request_scan=False
                change(phase='offline',device='',message=str(exc)[:190])
            time.sleep(.5)

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args): pass
    def reply(self,data,kind='application/json',status=200):
        if kind=='application/json':
            data=json.dumps(data).encode()
        self.send_response(status)
        self.send_header('Content-Type',kind)
        self.send_header('Content-Length',str(len(data)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Frame-Options','DENY')
        self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
        self.end_headers()
        try:self.wfile.write(data)
        except OSError:pass
    def do_GET(self):
        global heartbeat
        if self.headers.get('Host')!=URL[7:]:return self.reply({},status=403)
        if self.path=='/':
            heartbeat=time.monotonic()
            return self.reply((ROOT/'index.html').read_bytes(),'text/html; charset=utf-8')
        if self.path=='/health':return self.reply({'service':'NanoIQ'})
        if self.path=='/state':
            heartbeat=time.monotonic()
            with lock:
                obj=dict(state,focus=deepcopy(state["focus"]),rows=list(history)[:150])
                obj['cells']=[deepcopy(c) for c in state['cells'].values() if c['mibs'] or c['networks'] or c['hits']>=2]
            return self.reply(obj)
        if self.path=='/history':
            with lock: data=list(history)
            return self.reply(data)
        return self.reply({},status=404)
    def do_POST(self):
        global target,request_scan
        if (self.headers.get('Origin')!=URL or self.headers.get('Host')!=URL[7:]
            or self.headers.get('X-NanoIQ')!='1'):
            return self.reply({},status=403)
        with lock:
            if self.path=='/disconnect':
                target=''
                request_scan=False
                change(phase='closing',message='')
            elif self.path=='/scan' and state['phase']=='live':
                request_scan=True
                change(phase='scanning')
            elif self.path.startswith('/connect/') and self.path[9:] in state['ports'] and not target:
                target=self.path[9:]
                request_scan=True
                change(phase='connecting',message='')
            else: return self.reply({},status=409)
        return self.reply({'ok':True})

def main():
    global target,request_scan
    parser=argparse.ArgumentParser()
    parser.add_argument('--no-open',action='store_true')
    args=parser.parse_args()
    try:
        with urllib.request.urlopen(URL+'/health',timeout=.5) as response:
            if json.load(response).get('service')=='NanoIQ':
                if not args.no_open:webbrowser.open(URL)
                return
    except (OSError,ValueError):pass
    server=ThreadingHTTPServer((HOST,PORT),Handler)
    if 'COM12' in devices():
        target='COM12'
        request_scan=True
    threading.Thread(target=worker,daemon=True).start()
    print(URL,flush=True)
    if not args.no_open:webbrowser.open(URL)
    server.timeout=1
    while time.monotonic()-heartbeat<150:
        server.handle_request()
    server.server_close()
if __name__=='__main__':main()
