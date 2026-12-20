"""Loopback-only mission console. Standard-library Python; no package install needed."""
import argparse
from original.telemetry import to_csv
from collections import deque
import csv
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import math
from pathlib import Path
import socket
import threading
import time
import webbrowser
from urllib.parse import urlsplit
from flight import Flight, ROOT
from protocol import decode, encode

class Mission:
    def __init__(self, data_dir=None, udp_port=8050, telemetry_port=5011, backend='native'):
        from original_runtime import OriginalSession
        from original_fleet import OriginalFleet
        self.original=OriginalSession()
        self.fleet=OriginalFleet()
        self.external=backend=='cfs'
        if self.external:
            from cfs_backend import CfsFlight
            self.flight=CfsFlight()
        else:self.flight=Flight()
        self.lock=threading.RLock();self.running=False;self.speed=1
        self.events=deque(maxlen=100);self.history=deque(maxlen=1800);self.stop=threading.Event()
        self.error=None;self.sequence=0;self.last_event=None;self.udp_rejected=0;self.last_seq={}
        self.data=Path(data_dir or ROOT/'data');self.data.mkdir(exist_ok=True,parents=True)
        self.log_path=self.data/('flight-'+datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S-%f')+'.csv')
        self.log=self.log_path.open('w',newline='',encoding='utf-8');self.writer=csv.writer(self.log)
        self.writer.writerow(['run','time_s','program','authority','altitude_m','vertical_m_s','horizontal_m_s','throttle_pct','fuel_kg','alarm','contact','demo_scenario','stage','range_m','speed_m_s','mass_kg','released_kg','load_g','q_pa','target_failed'])
        self.run_id=1;self.last_record_time=None;self.last_record_scenario=None;self.udp=None;self.tlm=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.telemetry_port=telemetry_port
        if udp_port:
            self.udp=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
            try: self.udp.bind(('127.0.0.1',udp_port));self.udp.setblocking(False)
            except OSError: self.udp.close();self.tlm.close();self.log.close();raise
        self.record()

    def record(self):
        s=self.flight.snapshot()
        scenario=s.get('demo',{}).get('scenario',0)
        if self.external and self.last_record_time is not None and (s['time']<self.last_record_time or scenario!=self.last_record_scenario):
            self.history.clear();self.events.clear();self.last_event=None;self.run_id+=1
        self.last_record_time=s['time'];self.last_record_scenario=scenario
        if s['event']!=self.last_event:
            self.events.appendleft({'time':s['time'],'text':s['event']});self.last_event=s['event']
        d=s.get('demo',{})
        point=[s['time'],s['position'][2],s['velocity'][2],s['throttle'],d.get('range',0)]
        self.history.append(point)
        self.writer.writerow([self.run_id,s['time'],s['program'],s['authority'],s['position'][2],s['velocity'][2],math.hypot(*s['velocity'][:2]),s['throttle'],s['fuel'],s['alarm'],s['contact'],d.get('scenario',0),d.get('stage',0),d.get('range',0),d.get('speed',0),s['mass'],d.get('jettisoned',0),d.get('load',0),d.get('q',0),d.get('failed',0)])
        self.log.flush()
        if self.telemetry_port:
            self.sequence+=1
            self.tlm.sendto(encode(2,self.sequence,s),('127.0.0.1',self.telemetry_port))
        return s

    def snapshot(self):
        with self.lock:
            s=self.flight.snapshot()
            s.update(running=not s.get('paused',1) if self.external else self.running,speed=self.speed,events=list(self.events),history=list(self.history),runtime='NASA cFS / UDP bridge' if self.external else 'Native C simulation',error=self.error,udp_rejected=self.udp_rejected,run=self.run_id)
            return s

    def command(self,c):
        with self.lock:
            if not isinstance(c,dict) or not isinstance(c.get('command'),str): raise ValueError('Command object required')
            name=c['command']
            if self.external:
                if name=='speed':
                    if c.get('value')!=1:raise ValueError('cFS runs on its scheduler at 1x time')
                elif name=='key':self.flight.key(str(c.get('key','')))
                elif name=='deda':self.flight.deda(str(c.get('address','')),str(c.get('value','')))
                else:
                    a=float(c.get('a',0));b=float(c.get('b',0))
                    if not math.isfinite(a) or not math.isfinite(b):raise ValueError('Finite numbers required')
                    self.flight.command(name,a,b)
                # Reset histories only when the new phase/time is confirmed in telemetry.
                s=self.snapshot();s['event']='Command queued to cFS. Confirm execution in telemetry and cFE events.'
                return s
            if name=='start':
                s=self.flight.snapshot()
                if s['contact']: raise ValueError('Reset before starting a new flight')
                if not s.get('demo',{}).get('scenario') and s['program']==0 and s['authority']==1:self.flight.command('program',63)
                self.running=True
            elif name=='pause':self.running=False
            elif name=='demo_step':
                seconds=c.get('a',1)
                if self.running or not self.flight.snapshot().get('demo',{}).get('scenario') or isinstance(seconds,bool) or not isinstance(seconds,(int,float)) or not math.isfinite(seconds) or not .01<=seconds<=60:raise ValueError('Pause a mission demonstration first; step must be 0.01 to 60 seconds')
                self.flight.tick(int(seconds/.01+.5))
            elif name=='speed':
                if c.get('value') not in (1,5,20):raise ValueError('Speed must be 1, 5, or 20')
                self.speed=c['value']
            elif name=='key':
                before=self.flight.snapshot()
                self.flight.key(str(c.get('key','')))
                after=self.flight.snapshot()
                if after['engine'] and not before['engine']:self.running=True
                if not after['engine']:self.running=False
            elif name=='deda':self.flight.deda(str(c.get('address','')),str(c.get('value','')))
            elif name=='save':self.flight.checkpoint(self.data/'checkpoint.bin')
            elif name=='restore':
                self.flight.restore(self.data/'checkpoint.bin');self.running=False;self.history.clear();self.run_id+=1
                self.events.appendleft({'time':self.flight.snapshot()['time'],'text':'Checkpoint restored. Flight paused; press Resume.'})
            else:
                self.flight.command(name,float(c.get('a',0)),float(c.get('b',0)))
                if name in ('descent','mission','reset'):self.running=False;self.history.clear();self.events.clear();self.run_id+=1
                if name=='abort':self.running=True
            self.record()
            return self.snapshot()

    def run(self):
        previous=time.monotonic();accumulator=0;record_count=0
        try:
            while not self.stop.wait(.005):
                now=time.monotonic();elapsed=min(now-previous,.25);previous=now
                with self.lock:
                    if self.udp:
                        for _ in range(32): # Bounded ingest keeps guidance running under traffic.
                            try:data,addr=self.udp.recvfrom(9000)
                            except BlockingIOError:break
                            try:
                                kind,seq,c=decode(data)
                                old=self.last_seq.get(addr)
                                if kind!=1 or (old is not None and not 0 < ((seq-old)&0xffffffff) < 0x80000000):raise ValueError('Stale command')
                                if len(self.last_seq)>256:self.last_seq.clear()
                                self.last_seq[addr]=seq;self.command(c)
                            except (ValueError,TypeError,OverflowError,UnicodeError,OSError):self.udp_rejected+=1
                    if self.external:
                        accumulator+=elapsed
                        if accumulator>=.2:
                            accumulator=0
                            self.record()
                    elif self.running:
                        accumulator+=elapsed*self.speed
                        while accumulator>=.01:
                            self.flight.tick();accumulator-=.01;record_count+=1
                            if record_count>=20:
                                s=self.record();record_count=0
                                if s['contact'] or s['ags_mode']==2:self.running=False;accumulator=0;break
                    else:accumulator=0
        except Exception as exc:
            with self.lock:self.error=str(exc);self.running=False
        finally:
            with self.lock:
                self.log.close();self.tlm.close()
                if self.udp:self.udp.close()
                if self.external:self.flight.close()
                self.original.close()
                self.fleet.close()

def make_handler(mission):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args):pass
        def respond(self,status,body,kind='application/json',attachment=None):
            if not isinstance(body,bytes):body=json.dumps(body,allow_nan=False).encode()
            self.send_response(status);self.send_header('Content-Type',kind);self.send_header('Content-Length',str(len(body)))
            if attachment:self.send_header('Content-Disposition','attachment; filename="'+attachment+'"')
            self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers();self.wfile.write(body)
        def valid_host(self):
            return self.headers.get('Host') in (f'127.0.0.1:{self.server.server_port}',f'localhost:{self.server.server_port}')
        def do_GET(self):
            if not self.valid_host():self.respond(403,{'error':'Loopback host required'});return
            path=urlsplit(self.path).path
            if path=='/api/navigation/example':
                self.respond(200,(ROOT/'scenarios/dual-agc-initialization.json').read_bytes());return
            if path=='/api/navigation/transformed-example':
                self.respond(200,(ROOT/'scenarios/transformed-navigation-inputs.json').read_bytes());return
            if path=='/api/state':self.respond(200,mission.snapshot());return
            if path in ('/api/fleet/state','/api/fleet/trace.json'):
                self.respond(200,mission.fleet.command({'command':'state'}),attachment='apollo-synchronized-trace.json' if path.endswith('.json') else None);return
            if path=='/api/original/state':
                try:self.respond(200,mission.original.command({'command':'state'}))
                except ValueError as exc:self.respond(400,{'error':str(exc)})
                return
            if path=='/api/original/telemetry.csv':
                try:
                    state=mission.original.command({'command':'state'})
                    if state.get('kind')!='lvdc':raise ValueError('Load the LVDC to export its telemetry')
                    self.respond(200,to_csv(state['telemetry']),'text/csv; charset=utf-8','AS512-latest-telemetry.csv')
                except ValueError as exc:self.respond(400,{'error':str(exc)})
                return
            if path=='/api/log.csv':
                with mission.lock:mission.log.flush();data=mission.log_path.read_bytes()
                self.respond(200,data,'text/csv; charset=utf-8');return
            files={'/':('index.html','text/html; charset=utf-8'),'/app.js':('app.js','text/javascript; charset=utf-8'),'/style.css':('style.css','text/css; charset=utf-8')}
            files.update({'/missions':('missions.html','text/html; charset=utf-8'),'/missions.js':('missions.js','text/javascript; charset=utf-8'),'/missions.css':('missions.css','text/css; charset=utf-8')})
            files.update({'/original':('original.html','text/html; charset=utf-8'),'/original.js':('original.js','text/javascript; charset=utf-8'),'/original.css':('original.css','text/css; charset=utf-8')})
            files.update({'/synchronized':('synchronized.html','text/html; charset=utf-8'),'/synchronized.js':('synchronized.js','text/javascript; charset=utf-8')})
            if path not in files:self.respond(404,{'error':'Not found'});return
            name,mime=files[path];self.respond(200,(ROOT/'web'/name).read_bytes(),mime)
        def do_POST(self):
            origin=self.headers.get('Origin')
            if not self.valid_host() or (origin and origin not in (f'http://127.0.0.1:{self.server.server_port}',f'http://localhost:{self.server.server_port}')):
                self.respond(403,{'error':'Same-origin requests required'});return
            if self.path not in ('/api/command','/api/original/command','/api/fleet/command','/api/backend/shutdown','/api/navigation/prepare'):self.respond(404,{'error':'Not found'});return
            try:
                length=int(self.headers.get('Content-Length','0'))
                maximum=32768 if self.path=='/api/navigation/prepare' else 4096
                if length<1 or length>maximum or self.headers.get_content_type()!='application/json':raise ValueError(f'JSON body required; maximum {maximum} bytes')
                self.connection.settimeout(3)
                raw=self.rfile.read(length)
                if self.path=='/api/navigation/prepare':
                    from navigation_initialization import compile_bytes
                    self.respond(200,compile_bytes(raw));return
                c=json.loads(raw,parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Non-finite JSON')))
                if self.path=='/api/backend/shutdown':
                    if c!={'command':'shutdown'}:raise ValueError('Explicit shutdown command required')
                    self.respond(202,{'shutdown_requested':True});self.wfile.flush()
                    threading.Thread(target=self.server.shutdown,daemon=True).start()
                    return
                target=mission.fleet if self.path=='/api/fleet/command' else mission.original if self.path=='/api/original/command' else mission
                result=target.command(c)
                self.respond(200,result)
            except (ValueError,UnicodeError,TypeError,OverflowError,OSError) as exc:self.respond(400,{'error':str(exc)})
    return Handler

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',type=int,default=8088);parser.add_argument('--udp-port',type=int,default=8050)
    parser.add_argument('--telemetry-port',type=int,default=5011);parser.add_argument('--no-browser',action='store_true')
    parser.add_argument('--backend',choices=['native','cfs'],default='native')
    args=parser.parse_args()
    mission=Mission(udp_port=args.udp_port,telemetry_port=args.telemetry_port,backend=args.backend)
    server=ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(mission));server.daemon_threads=True
    worker=threading.Thread(target=mission.run,daemon=True);worker.start()
    url=f'http://127.0.0.1:{args.port}'
    print(f'Apollo Flight Lab: {url}\nBackend: {args.backend}. Press Ctrl+C to stop.',flush=True)
    if not args.no_browser:webbrowser.open(url)
    try:server.serve_forever()
    except KeyboardInterrupt:pass
    finally:mission.stop.set();worker.join(timeout=3);server.server_close()

if __name__=='__main__':main()
