"""Replay a coupled original-engine fleet in a fresh runtime and compare continuation."""
import argparse,json,uuid
from pathlib import Path
from cfs_live import LiveCfs
from cfs_console_service import stop_children
from cfs_vehicle import Bridge
from isolated_cfs import DiagnosticIsolation
from run_recovery_cfs_acceptance import wait_core
from fleet_checkpoint import capture,digest,runtime_identity

def execute(runtime,output):
 output=Path(output);output.mkdir(parents=True,exist_ok=False)
 summary=dict(passed=False,method='deterministic replay',historical_mission_validated=False)
 identity=runtime_identity(runtime);checkpoint=None;expected=[];baseline_origin=None
 try:
  for mode in ('baseline','restored'):
   core=console=None
   try:
    with (output/(mode+'-core.log')).open('w') as log:
     isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log);wait_core(core,output/(mode+'-core.log'))
     assert runtime_identity(runtime)==identity,'Runtime identity changed'
     console=LiveCfs(runtime_identity=identity)
     def call(name,**kw):
      result=console.command(dict(command=name,revision=console.revision,session_id=console.session_id,request_id=str(uuid.uuid4()),**kw))
      assert result['ok'],result.get('error')
      return result
     call('connect')
     if mode=='baseline':
      call('step',seconds=2)
      config=json.loads((Path(__file__).parent/'scenarios/radar-response-bench.json').read_text())
      config['body_rate_rad_s']=[.0001,.0002,.0003]
      config['rigid_body']['external_body_torque_nm']=[0,0,0]
      call('vehicle',configuration=config);call('navigation');call('attitude')
      call('step',seconds=.2)
      checkpoint=console.checkpoint()
      (output/'checkpoint.json').write_text(json.dumps(checkpoint,indent=2))
      summary['checkpoint_sequence']=console.sequence
      summary['pending_navigation_words']=len(console.link.pending)
     else:
      call('restore_checkpoint',checkpoint=checkpoint)
      assert console.last_restore['status']=='verified'
      summary['restore']=console.last_restore
     for index,command in enumerate([dict(command='step',seconds=.1),dict(command='separate'),dict(command='step',seconds=.2)]):
      name=command['command'];call(name,**{k:v for k,v in command.items() if k!='command'})
      actual=capture(console)
      if mode=='baseline':expected.append(actual)
      else:
       assert actual==expected[index],('Continuation diverged',index)
     if mode=='restored':
      pid=core.pid
      call('reset_fleet')
      assert core.poll() is None and core.pid==pid
      assert capture(console)==checkpoint['body']['origin'],'Reload did not reproduce pristine state'
      call('restore_checkpoint',checkpoint=checkpoint)
      for index,command in enumerate([dict(command='step',seconds=.1),dict(command='separate'),dict(command='step',seconds=.2)]):
       call(command['command'],**{k:v for k,v in command.items() if k!='command'})
       assert capture(console)==expected[index],('Reload continuation differs',index)
      summary['engine_only_reload_passed']=True
      from run_recovery_cfs_acceptance import DropAcknowledgement
      original=console.bridge.commands
      console.bridge.commands=DropAcknowledgement(original)
      try:
       failed=console.command(dict(command='step',seconds=.02,revision=console.revision,session_id=console.session_id,request_id=str(uuid.uuid4())))
       assert not failed['ok'] and console.fault and console.pause_uncertain
      finally:console.bridge.commands=original
      (output/'uncertain-pause.json').write_text(json.dumps(console.export(),indent=2))
      call('reset_fleet')
      assert core.poll() is None and core.pid==pid
      call('restore_checkpoint',checkpoint=checkpoint)
      for index,command in enumerate([dict(command='step',seconds=.1),dict(command='separate'),dict(command='step',seconds=.2)]):
       call(command['command'],**{k:v for k,v in command.items() if k!='command'})
       assert capture(console)==expected[index],('Fault recovery continuation differs',index)
      summary['uncertain_pause_checkpoint_recovery_passed']=True
      call('reset_fleet')
      summary['p06']={}
      for target in ('LM','CM'):
       procedure=json.loads((Path(__file__).parent/('procedures/'+target.lower()+'-p06-standby-wake.json')).read_text())
       call('procedure',procedure=procedure)
       assert console.last_procedure['passed']
       summary['p06'][target]=console.last_procedure
      call('reset_fleet')
      call('restore_checkpoint',checkpoint=checkpoint)
      for index,command in enumerate([dict(command='step',seconds=.1),dict(command='separate'),dict(command='step',seconds=.2)]):
       call(command['command'],**{k:v for k,v in command.items() if k!='command'})
       assert capture(console)==expected[index],('Post-P06 reload differs',index)
     (output/(mode+'-final.json')).write_text(json.dumps(capture(console),indent=2))
     summary[mode+'_isolation']=isolation.evidence(core)
   finally:
    if console:console.close()
    if core:stop_children([core])
  summary.update(passed=True,continued_boundaries=15,comparisons=3,final_state_hash=digest(expected[-1]))
 except Exception as error:summary['error']=str(error)
 (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
 return summary

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 result=execute(a.runtime,a.output);print(json.dumps(result),flush=True);raise SystemExit(0 if result['passed'] else 1)
