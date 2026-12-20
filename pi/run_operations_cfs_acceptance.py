"""Real original-engine lockstep run and PRO standby circuit acceptance."""
import argparse,json,threading,uuid,urllib.request
from pathlib import Path
from http.server import ThreadingHTTPServer
from cfs_live import LiveCfs
from cfs_browser import handler
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from run_recovery_cfs_acceptance import wait_core
from run_dsky_cfs_acceptance import ObservedBridge

def execute(runtime,output,port=8096):
 output=Path(output);output.mkdir(parents=True,exist_ok=False)
 summary=dict(passed=False,historical_mission_validated=False,real_time_qualified=False)
 core=console=server=thread=None
 try:
  with (output/'core.log').open('w') as log:
   isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log);wait_core(core,output/'core.log')
   bridge=ObservedBridge();console=LiveCfs(lambda:bridge,recording_directory=output/'records')
   server=ThreadingHTTPServer(('127.0.0.1',port),handler(console))
   thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
   url='http://127.0.0.1:'+str(port)
   def call(name,**kw):
    s=console.snapshot()
    payload=dict(command=name,session_id=s['session_id'],revision=s['revision'],request_id=str(uuid.uuid4()),**kw)
    req=urllib.request.Request(url+'/api/command',json.dumps(payload).encode(),{'Content-Type':'application/json'})
    with urllib.request.urlopen(req,timeout=600) as response:r=json.load(response)
    assert r['ok'],r
    return r['state']
   call('connect')
   state=call('run',seconds=60,wall_seconds=300)
   assert state['last_run']['status']=='completed',state['last_run']
   assert state['sequence']==3000
   assert len(state['computers'])==4 and all(c['paused']==1 and c['step_sequence']==3000 for c in state['computers'].values())
   summary['sustained_run']=state['last_run']
   summary['standby_circuit']={}
   for target in ('LM','CM'):
    # Synthetic enable contact: this validates the engine standby circuit,
    # not a historical P06 power-down procedure or crew checklist.
    call('input',computer=target,action='input_bit',address=(10<<9)|0o13,value=1)
    state=call('key',computer=target,key='PRO',hold_seconds=2)
    asleep=state['computers'][target]['state']['standby']
    assert asleep==1,(target,'standby not reached',state)
    assert state['last_key']['release_confirmed']
    state=call('key',computer=target,key='PRO',hold_seconds=2)
    assert state['computers'][target]['state']['standby']==0,(target,'wake failed')
    summary['standby_circuit'][target]=dict(standby=asleep,wake=0,synthetic_enable=True,last_key=state['last_key'])
   before=console.sequence
   bridge.on_step=lambda name:console.request_pause() if name=='CM' else None
   state=call('run',seconds=60);bridge.on_step=None
   assert state['last_run']['status']=='cancelled' and state['sequence']==before+1
   assert {c['step_sequence'] for c in state['computers'].values()}=={before+1}
   summary.update(cancelled_run=state['last_run'],isolation=isolation.evidence(core),passed=True)
   (output/'journal.json').write_text(json.dumps(console.export(),indent=2))
 except Exception as error:summary['error']=str(error)
 finally:
  if server:server.shutdown();server.server_close();thread.join()
  if console:console.close()
  if core:stop_children([core]);summary['core_stopped']=core.poll() is not None
  summary['passed'] &= summary.get('core_stopped',False)
  (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
 return summary

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);p.add_argument('--port',type=int,default=8096);a=p.parse_args()
 result=execute(a.runtime,a.output,a.port);print('PASS' if result['passed'] else result.get('error'),flush=True);raise SystemExit(0 if result['passed'] else 1)
