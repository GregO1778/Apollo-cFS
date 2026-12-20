"""Original CM/LM DSKY controls through HTTP and real cFS; exclusive ports required."""
import argparse,copy,json,threading,time,uuid
from pathlib import Path
from http.server import ThreadingHTTPServer
from cfs_live import LiveCfs
from cfs_vehicle import Bridge
from cfs_browser import handler
from cfs_console_service import request,stop_children
from isolated_cfs import DiagnosticIsolation
from run_recovery_cfs_acceptance import wait_core
from original_runtime import decode_dsky

# Independent fixed expected hardware codes, not imported from production keys.
CODES={'VERB':17,'NOUN':31,'ENTER':28,'RSET':18,'CLR':30,'KEY REL':25,'+':26,'-':27,'0':16,**{str(i):i for i in range(1,10)}}

class ObservedBridge(Bridge):
 def __init__(self):
  super().__init__();self.samples=[];self.on_step=None
 def command(self,name,action,address=0,value=0):
  result=super().command(name,action,address,value)
  if name in ('LM','CM') and (action=='input' and address==13 or action=='input_bit' and address==(13<<9)|26):
   port=address&511
   read=super().command(name,'input_read',port)
   self.samples.append(dict(computer=name,action=action,address=address,value=value,read=read['input_read']))
  if action=='step' and self.on_step:self.on_step(name)
  return self.states[name]

def execute(runtime,output,port=8096):
 output=Path(output);output.mkdir(parents=True,exist_ok=False)
 summary=dict(passed=False,cases={},historical_mission_validated=False)
 core=console=server=thread=None
 try:
  with (output/'core.log').open('w') as log:
   isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log);wait_core(core,output/'core.log')
   bridge=ObservedBridge();console=LiveCfs(lambda:bridge,recording_directory=output/'records')
   server=ThreadingHTTPServer(('127.0.0.1',port),handler(console))
   thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
   url='http://127.0.0.1:'+str(port)
   def call(name,**kw):
    s=request(url+'/api/state')
    r=request(url+'/api/command',dict(command=name,session_id=s['session_id'],revision=s['revision'],request_id=str(uuid.uuid4()),**kw))
    assert r['ok'],r
    return r['state']
   call('connect');call('step',seconds=2)
   expected_display=dict(program='88',verb='88',noun='88',registers=['+88888']*3)
   for target in ('LM','CM'):
    for key in ('RSET','VERB','3','5','ENTER'):call('key',computer=target,key=key)
    state=call('step',seconds=1)
    display=decode_dsky(state['computers'][target]['state']['relays'])
    assert display==expected_display,(target,display)
    summary['cases'][target]=dict(v35_display=display,keys=[])
   for target in ('LM','CM'):
    for key,code in CODES.items():
     before=console.sequence;offset=len(bridge.samples)
     state=call('key',computer=target,key=key)
     samples=bridge.samples[offset:]
     assert len(samples)==2 and [s['read'] for s in samples]==[code,0],samples
     assert state['sequence']==before+15 and state['last_key']['complete']
     assert {s['step_sequence'] for s in state['computers'].values()}=={before+15}
     summary['cases'][target]['keys'].append(dict(key=key,samples=samples,sequence=state['sequence']))
    # Non-PRO bits deliberately differ from the all-ones default.
    call('input',computer=target,action='input_bit',address=(2<<9)|26,value=0)
    initial=bridge.command(target,'input_read',26)['input_read'];offset=len(bridge.samples)
    state=call('key',computer=target,key='PRO')
    samples=bridge.samples[offset:]
    assert [s['read'] for s in samples]==[initial&~0o20000,initial|0o20000],samples
    summary['cases'][target]['keys'].append(dict(key='PRO',initial=initial,samples=samples))
    before=console.sequence;offset=len(bridge.samples)
    bridge.on_step=lambda name:console.request_pause() if name=='LM' else None
    state=call('key',computer=target,key='PRO');bridge.on_step=None
    assert state['sequence']==before+1 and state['last_key']['cancelled']
    assert state['last_key']['release_confirmed'] and not state['last_key']['complete']
    assert bridge.samples[-1]['read']==initial|0o20000
    summary['cases'][target]['cancelled_pro']=dict(sequence=state['sequence'],key=state['last_key'],samples=bridge.samples[offset:])
   summary.update(passed=True,isolation=isolation.evidence(core),final_state=console.snapshot())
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
