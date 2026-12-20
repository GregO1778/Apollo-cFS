"""Live HTTP acceptance; requires a fresh original cFS runtime and console."""
import argparse,json,time,uuid,urllib.request,urllib.error
from pathlib import Path

def run(url, already_connected=False):
 def get(path):
  with urllib.request.urlopen(url+path,timeout=15) as r:return json.load(r)
 s=get('/api/state');report=dict(passed=False,real_time_validated=False,checkpoint_restore_supported=False,operations=[]);start=time.monotonic()
 def send(name,**kw):
  nonlocal s
  c=dict(command=name,revision=s['revision'],session_id=s['session_id'],request_id=str(uuid.uuid4()),**kw)
  req=urllib.request.Request(url+'/api/command',json.dumps(c).encode(),{'Content-Type':'application/json'})
  try:
   with urllib.request.urlopen(req,timeout=180) as r:result=json.load(r)
  except urllib.error.HTTPError as error:
   try:
    with error:failure=json.load(error)
   except (ValueError,UnicodeError):raise error
   if isinstance(failure,dict):
    if isinstance(failure.get('state'),dict):s=failure['state']
    report['failed_command']=name;report['failure_response']=failure
    raise ValueError(f"HTTP {error.code}: {failure.get('error','command rejected')}") from error
   raise error
  if not result.get('ok'):raise ValueError(result.get('error'))
  s=result['state'];report['operations'].append(dict(command=name,seconds=s['seconds'],paused=s['all_computers_paused']))
  return c,result
 try:
  if already_connected:
   if not s.get('connected') or not s.get('all_computers_paused') or len(s.get('computers',{}))!=4 or any(c.get('cycles')!=0 for c in s['computers'].values()):raise ValueError('Expected four connected, fresh paused computers')
  else:send('connect')
  if s['seconds']!=0:raise ValueError('Acceptance requires fresh flight computers')
  c,first=send('step',seconds=.02)
  req=urllib.request.Request(url+'/api/command',json.dumps(c).encode(),{'Content-Type':'application/json'})
  with urllib.request.urlopen(req,timeout=30) as r:duplicate=json.load(r)
  if duplicate!=first or get('/api/state')['sequence']!=1:raise ValueError('Duplicate advanced the computers')
  report['duplicate_suppressed']=True
  for _ in range(13):send('step',seconds=5)
  report['continued_beyond_60_seconds']=s['seconds']>60
  p=dict(name='Live continuation input/check',duration=.04,events=[dict(at=0,computer='LM',action='input_bit',address=(5<<9)|0o31,value=1)],checks=[dict(at=.04,computer='LM',path=['paused'],equals=1)])
  send('procedure',procedure=p);report['procedure_passed']=s['last_procedure']['passed']
  send('vehicle',configuration=get('/api/example'));send('navigation');send('step',seconds=.2);send('separate');send('step',seconds=.2)
  report['vehicle_started_after_initialization']=s['vehicle_started_at'];report['vehicle_seconds']=s['vehicle']['seconds'];report['released_body']=s['vehicle']['released_body'] is not None
  send('pause');report['all_computers_paused']=s['all_computers_paused'];report['final_state']=s
  report['journal']=get('/api/trace.json');report['passed']=all(report[k] for k in ('duplicate_suppressed','continued_beyond_60_seconds','procedure_passed','released_body','all_computers_paused'))
 except Exception as e:
  report['error']=str(e)
  try:send('pause')
  except Exception as cleanup:report['pause_error']=str(cleanup)
 report['wall_seconds']=time.monotonic()-start
 return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--url',default='http://127.0.0.1:8094');p.add_argument('--output',type=Path,default=Path('validation/cfs-browser-acceptance.json'));a=p.parse_args();r=run(a.url);a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n');print('PASS' if r['passed'] else 'FAIL: '+r.get('error','acceptance failed'));raise SystemExit(0 if r['passed'] else 1)
