"""DEDA HTTP/cFS acceptance against a separately executing native FP8."""
import argparse,json,threading,uuid,urllib.request
from pathlib import Path
from http.server import ThreadingHTTPServer
from original_runtime import Computer
from cfs_vehicle import Bridge
from cfs_live import LiveCfs
from cfs_browser import handler
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from run_recovery_cfs_acceptance import wait_core
from deda_controls import display

def request(url,payload=None):
 # DEDA advances 3.3 simulation seconds through hundreds of verified commands.
 # Keep the supervisor's short health timeout separate from this command budget.
 req=urllib.request.Request(url,data=None if payload is None else json.dumps(payload).encode(),headers={'Content-Type':'application/json'})
 with urllib.request.urlopen(req,timeout=60) as response:return json.load(response)

class ComparedBridge(Bridge):
 def __init__(self):
  super().__init__();self.native=Computer('FP8');self.comparisons=0;self.on_step=None
 def command(self,name,action,address=0,value=0):
  result=super().command(name,action,address,value)
  if name=='AGS':
   n=self.native
   if action=='step':n.advance(.02)
   elif action=='input_bit':assert n.lib.cpu_input_bit(address&511,address>>9,value)==0
   elif action=='deda_read':assert n.lib.cpu_deda(format(address,'03o').encode())==0
   elif action=='deda_enter':
    text=format(address,'03o')+('1' if value>=100000 else '0')+format(value%100000,'05d')
    assert n.lib.cpu_deda(text.encode())==0
   elif action not in ('pause','input_read'):raise ValueError('Unexpected mirrored operation '+action)
   expected=json.loads(n.lib.cpu_status())
   for key,value in expected.items():assert result['state'][key]==value,(key,result['state'][key],value)
   self.comparisons+=1
  if action=='step' and self.on_step:self.on_step(name)
  return result

def execute(runtime,output,port=8096):
 output=Path(output);output.mkdir(parents=True,exist_ok=False)
 summary=dict(passed=False,cases=[]);core=console=server=thread=None
 try:
  with (output/'core.log').open('w') as log:
   isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log);wait_core(core,output/'core.log')
   bridge=ComparedBridge();console=LiveCfs(lambda:bridge,recording_directory=output/'records')
   server=ThreadingHTTPServer(('127.0.0.1',port),handler(console));thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
   url='http://127.0.0.1:'+str(port)
   def call(command,**kw):
    s=request(url+'/api/state');r=request(url+'/api/command',dict(command=command,request_id=str(uuid.uuid4()),revision=s['revision'],session_id=s['session_id'],**kw))
    assert r['ok'],r
    return r['state']
   call('connect');call('step',seconds=2)
   state=call('deda',operation='read',address='410')
   assert display(state['computers']['AGS']['state'])['value']=='+00000'
   summary['cases'].append(dict(operation='initial read',display=display(state['computers']['AGS']['state'])))
   for value in ('+10000','-10000','-00000','+00000'):
    state=call('deda',operation='enter',address='410',value=value)
    assert state['last_deda']['complete'] and state['last_deda']['release_confirmed']
    if value=='+10000':assert bridge.native.lib.cpu_memory(0,0o410)==2**14
    state=call('deda',operation='read',address='410')
    observed=display(state['computers']['AGS']['state'])
    assert observed['address']=='410'
    assert observed['value']==value,(value,observed)
    summary['cases'].append(dict(operation='enter/read',input=value,display=observed))
   for op in ('hold','clear'):
    state=call('deda',operation=op);assert state['last_deda']['complete']
    assert state['computers']['AGS']['state']['deda_input']&0o36000==0o36000
    summary['cases'].append(dict(operation=op,display=display(state['computers']['AGS']['state'])))
   before=console.sequence
   bridge.on_step=lambda name:console.request_pause() if name=='LM' else None
   state=call('deda',operation='enter',address='410',value='+10000');bridge.on_step=None
   assert state['sequence']==before+1 and state['last_deda']['cancelled']
   assert state['last_deda']['release_confirmed'] and not state['last_deda']['complete']
   assert state['computers']['AGS']['state']['deda_input']&0o36000==0o36000
   summary.update(passed=True,comparisons=bridge.comparisons,cancelled=state['last_deda'],
                  isolation=isolation.evidence(core),final_state=state)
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
