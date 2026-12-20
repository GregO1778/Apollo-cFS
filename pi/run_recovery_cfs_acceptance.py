"""Real Linux cFS lost-acknowledgement containment and fresh-run acceptance.

Drops one received UDP queue acknowledgement after a selected real STEP was
sent; never installs a fault mode in flight applications or browser endpoints.
Requires exclusive bridge ports and an unused HTTP port.
"""
import argparse,copy,json,socket,subprocess,sys,time,uuid
from pathlib import Path
from cfs_live import LiveCfs
from cfs_vehicle import Bridge
from original_cfs_client import TARGETS
from isolated_cfs import DiagnosticIsolation
from cfs_console_service import stop_children,request

class DropAcknowledgement:
 def __init__(self,sock):self.sock=sock
 def send(self,data):return self.sock.send(data)
 def recv(self,size):
  self.sock.recv(size)
  raise socket.timeout('Injected loss of queued-command acknowledgement')
 def close(self):self.sock.close()

class FaultBridge(Bridge):
 def __init__(self,target):
  super().__init__();self.target=target;self.injected=False
 def command(self,name,action,address=0,value=0):
  if name==self.target and action=='step' and not self.injected:
   self.injected=True;original=self.commands;self.commands=DropAcknowledgement(original)
   try:return super().command(name,action,address,value)
   finally:self.commands=original
  return super().command(name,action,address,value)

def command(console,name,**kw):
 return console.command(dict(command=name,revision=console.revision,session_id=console.session_id,request_id=str(uuid.uuid4()),**kw))

def wait_core(core,log):
 deadline=time.monotonic()+30
 while time.monotonic()<deadline:
  if core.poll() is not None:raise RuntimeError('Core exited during startup')
  if 'OPERATIONAL' in log.read_text(errors='replace'):return
  time.sleep(.1)
 raise TimeoutError('Core startup timed out')

def execute(runtime,output,port=8096):
 output=Path(output);output.mkdir(parents=True,exist_ok=False)
 summary=dict(passed=False,cases={},checkpoint_restore_supported=False)
 try:
  for target in TARGETS:
   directory=output/target;directory.mkdir();core=None;console=None
   case=dict(passed=False)
   try:
    with (directory/'core.log').open('w') as log:
     isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log);wait_core(core,directory/'core.log')
     console=LiveCfs(lambda:FaultBridge(target),recording_directory=directory/'records')
     assert command(console,'connect')['ok']
     assert command(console,'vehicle',configuration={})['ok']
     before=console.snapshot()
     failed=command(console,'step',seconds=.02)
     assert not failed['ok'] and failed['state']['recovery']['required']
     assert failed['state']['sequence']==0 and failed['state']['vehicle']==before['vehicle']
     # Reconfirmation may succeed even though the failed interval cannot be committed.
     paused=console.request_pause()['state']
     assert paused['all_computers_paused'] and paused['recovery']['pause_confirmed']
     observed={n:s['step_sequence'] for n,s in paused['computers'].items()}
     expected={n:int(TARGETS.index(n)<=TARGETS.index(target)) for n in TARGETS}
     assert observed==expected,(observed,expected)
     count=console.bridge.sent
     rejected=command(console,'step',seconds=.02)
     assert not rejected['ok'] and console.bridge.sent==count
     assert command(console,'disconnect')['ok']
     blocked=command(console,'connect')
     assert not blocked['ok'] and not blocked['state']['connected']
     assert blocked['state']['vehicle']==before['vehicle']
     saved=json.loads(next((directory/'records').glob('recovery-*.json')).read_text())
     assert saved['recovery']['required'] and saved['recovery']['failed_request']['command']=='step'
     case.update(passed=True,observed=observed,expected=expected,failure=failed,
                 after_pause=paused,reconnect=blocked,journal=console.export(),isolation=isolation.evidence(core))
   except Exception as error:case['error']=str(error)
   finally:
    if console:console.close()
    if core:
     stop_children([core]);case['core_stopped']=core.poll() is not None;case['passed'] &= case['core_stopped']
    summary['cases'][target]=case
    (directory/'result.json').write_text(json.dumps(case,indent=2)+'\n')
   print(target,case['passed'],flush=True)
   if not case['passed']:raise RuntimeError('Fault containment failed for '+target+': '+case.get('error','cleanup'))
  # Recovery is a new supervised runtime, not reconnecting to damaged execution.
  service=None
  try:
   with (output/'fresh-service.log').open('w') as log:
    service=subprocess.Popen([sys.executable,str(Path(__file__).with_name('cfs_console_service.py')),
        '--runtime',str(runtime),'--output',str(output/'fresh-service'),'--port',str(port)],stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+60;status_file=output/'fresh-service/status.json'
    while time.monotonic()<deadline:
     if service.poll() is not None:raise RuntimeError('Fresh supervisor exited')
     if status_file.exists() and json.loads(status_file.read_text()).get('status')=='ready':break
     time.sleep(.2)
    else:raise TimeoutError('Fresh supervisor did not become ready')
    url='http://127.0.0.1:'+str(port);state=request(url+'/api/state')
    assert not state['recovery'] and state['sequence']==0 and state['all_computers_paused']
    assert len(state['computers'])==4 and all(s['cycles']==0 for s in state['computers'].values())
    result=request(url+'/api/command',dict(command='step',seconds=.02,request_id=str(uuid.uuid4()),session_id=state['session_id'],revision=state['revision']))
    assert result['ok'] and result['state']['sequence']==1 and not result['state']['recovery']
    summary['fresh_restart']=dict(passed=True,initial=state,advanced=result['state'])
  finally:
   if service:
    stop_children([service])
    status=json.loads((output/'fresh-service/status.json').read_text())
    summary['fresh_service_stopped']=status['status']=='stopped'
  # Induce a real out-of-console step and require supervisor evidence retention.
  service=None
  try:
   with (output/'supervised-fault.log').open('w') as log:
    folder=output/'supervised-fault'
    service=subprocess.Popen([sys.executable,str(Path(__file__).with_name('cfs_console_service.py')),
        '--runtime',str(runtime),'--output',str(folder),'--port',str(port)],stdout=log,stderr=subprocess.STDOUT)
    deadline=time.monotonic()+60
    while time.monotonic()<deadline:
     if service.poll() is not None:raise RuntimeError('Fault supervisor exited before readiness')
     if (folder/'status.json').exists() and json.loads((folder/'status.json').read_text()).get('status')=='ready':break
     time.sleep(.2)
    else:raise TimeoutError('Fault supervisor startup timed out')
    from original_cfs_client import encode
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
     sock.settimeout(5);sock.connect(('127.0.0.1',8052));sock.send(encode('LM','step',1,2))
     assert json.loads(sock.recv(1024))['queued_on_bus']
    # Queue acknowledgement precedes engine execution and telemetry delivery.
    # Refresh until the external step is observed, not just once at queue time.
    deadline=time.monotonic()+30
    while service.poll() is None and time.monotonic()<deadline:
     try:
      observed=request('http://127.0.0.1:'+str(port)+'/api/state')
      if observed.get('recovery'):break
     except OSError:
      if (folder/'failure-record.json').exists():break
     time.sleep(.1)
    assert observed['recovery']['required'] and observed['recovery']['pause_confirmed']
    assert observed['sequence']==0 and observed['all_computers_paused']
    # A confirmed paused quarantine stays available for explicit operator recovery.
    time.sleep(2)
    assert service.poll() is None
    incident=Path(__file__).parent/'data/cfs-recordings'/('recovery-'+observed['session_id']+'.json')
    assert incident.is_file(), 'Recovery incident was not persisted'
    record=json.loads(incident.read_text())
    (folder/'recovery-incident.json').write_text(json.dumps(record,indent=2)+'\\n')
    assert record['recovery']['required']
    summary['supervisor_fault_capture']=dict(passed=True,quarantine_available=True,state=observed,record=record)

  finally:
   if service:stop_children([service])
  summary['passed']=summary['fresh_restart']['passed'] and summary['fresh_service_stopped'] and summary['supervisor_fault_capture']['passed']
 except Exception as error:summary['error']=str(error)
 finally:(output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
 return summary

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=8096);a=p.parse_args()
 import signal
 def terminate(signum,frame):raise RuntimeError('Acceptance interrupted by signal '+str(signum))
 signal.signal(signal.SIGTERM,terminate)
 r=execute(a.runtime,a.output,a.port);print('PASS' if r['passed'] else r.get('error'),flush=True);raise SystemExit(0 if r['passed'] else 1)
