"""Loopback HTTP console for original cFS engines; run on the cFS Linux host."""
import argparse,json,threading,signal,shutil
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
from cfs_live import LiveCfs
ROOT=Path(__file__).resolve().parent

def handler(controller):
 class Handler(BaseHTTPRequestHandler):
  def log_message(self,*args):pass
  def send(self,status,body,mime='application/json'):
   if not isinstance(body,bytes):body=json.dumps(body,allow_nan=False).encode()
   self.send_response(status);self.send_header('Content-Type',mime);self.send_header('Content-Length',str(len(body)));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self'; frame-ancestors 'none'; base-uri 'none'");self.end_headers();self.wfile.write(body)
  def trusted(self):
   origins=(f'http://127.0.0.1:{self.server.server_port}',f'http://localhost:{self.server.server_port}')
   return self.headers.get('Host') in tuple(x[7:] for x in origins) and (self.headers.get('Origin') is None or self.headers['Origin'] in origins)
  def do_GET(self):
   if not self.trusted():self.send(403,{'error':'Loopback same-origin requests only'});return
   if self.path=='/api/health':self.send(200,controller.snapshot());return
   if self.path=='/api/state':self.send(200,controller.refresh());return
   if self.path=='/api/checkpoint.json':
    try:self.send(200,controller.checkpoint())
    except (ValueError,TypeError,OSError) as error:self.send(409,{'error':str(error)})
    return
   if self.path=='/api/trace.json':
    self.send(200,controller.export());return
   if self.path in ('/api/recording.jsonl','/api/wire-recording.jsonl'):
    recording=controller.recording if self.path=='/api/recording.jsonl' else (controller.wire_recording.history.record if controller.wire_recording else None)
    if not recording or recording.active:self.send(409,{'error':'Stop the recording before downloading it'});return
    try:
     if recording.path.name.endswith('.segments.json'):
      from segmented_recording import manifest,iter_lines
      parts=manifest(recording.path)
      # Validate all parts before sending HTTP success, then stream the exact
      # continuous JSONL bytes without creating a second large disk copy.
      for _ in iter_lines(recording.path):pass
      paths=[recording.path.parent/p['file'] for p in parts['parts']];size=parts['bytes']
     else:paths=[recording.path];size=recording.path.stat().st_size
    except (ValueError,OSError,TypeError) as error:self.send(409,{'error':'Recording unavailable: '+str(error)});return
    self.send_response(200);self.send_header('Content-Type','application/x-ndjson');self.send_header('Content-Length',str(size));self.send_header('Cache-Control','no-store');self.send_header('X-Content-Type-Options','nosniff');self.end_headers()
    for path in paths:
     with path.open('rb') as stream:shutil.copyfileobj(stream,self.wfile)
    return
   if self.path in ('/api/procedures/lm-p06.json','/api/procedures/cm-p06.json'):
    target='lm' if '/lm-' in self.path else 'cm'
    self.send(200,(ROOT/'procedures'/(target+'-p06-standby-wake.json')).read_bytes());return
   if self.path=='/api/example':self.send(200,(ROOT/'scenarios/radar-response-bench.json').read_bytes());return
   files={'/':('cfs.html','text/html; charset=utf-8'),'/cfs.js':('cfs.js','text/javascript; charset=utf-8'),'/cfs.css':('cfs.css','text/css; charset=utf-8')}
   if self.path not in files:self.send(404,{'error':'Not found'});return
   name,mime=files[self.path];self.send(200,(ROOT/'web'/name).read_bytes(),mime)
  def do_POST(self):
   if not self.trusted():self.send(403,{'error':'Loopback same-origin requests only'});return
   if self.path!='/api/command':self.send(404,{'error':'Not found'});return
   try:
    n=int(self.headers.get('Content-Length','0'))
    if not 0<n<=1048576 or self.headers.get_content_type()!='application/json':raise ValueError('JSON body required, maximum one MiB')
    self.connection.settimeout(5)
    c=json.loads(self.rfile.read(n),parse_constant=lambda _:(_ for _ in ()).throw(ValueError('Nonfinite JSON')))
    result=controller.command(c);self.send(200 if result.get('ok',True) else 409,result)
   except (ValueError,KeyError,TypeError,OverflowError,OSError) as e:self.send(400,{'error':str(e),'state':controller.snapshot()})
 return Handler

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=8094);p.add_argument('--ready-file',type=Path);p.add_argument('--runtime',type=Path);a=p.parse_args()
 from fleet_checkpoint import runtime_identity
 controller=LiveCfs(recording_directory=ROOT/'data/cfs-recordings',runtime_identity=runtime_identity(a.runtime) if a.runtime else None,identity_check=(lambda:runtime_identity(a.runtime)) if a.runtime else None);server=ThreadingHTTPServer(('127.0.0.1',a.port),handler(controller));server.daemon_threads=True
 signal.signal(signal.SIGTERM,lambda *_:threading.Thread(target=server.shutdown,daemon=True).start())
 if a.ready_file:
  temporary=a.ready_file.with_suffix('.tmp')
  with temporary.open('x',encoding='utf-8') as ready:json.dump({'session_id':controller.session_id,'port':server.server_port},ready)
  temporary.replace(a.ready_file)
 print(f'Original cFS console: http://127.0.0.1:{a.port}',flush=True)
 try:server.serve_forever()
 except KeyboardInterrupt:pass
 finally:server.server_close();controller.close()
if __name__=='__main__':main()
