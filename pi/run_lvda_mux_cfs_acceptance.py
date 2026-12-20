"""Run real LVDC resolver-multiplexer PIO instructions in a disposable Linux cFS copy."""
import argparse,copy,hashlib,json,shutil,tempfile,time
from pathlib import Path
from cfs_vehicle import Bridge,check_barrier
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from lvda_mux_acceptance import native,write_image

def run(runtime,output):
 runtime=Path(runtime);output=Path(output);output.mkdir(parents=True,exist_ok=False)
 report=dict(passed=False,full_launch_validated=False,flight_calibration_verified=False)
 core=None;bridge=None
 original=runtime/'cf/AS512-runtime.tsv';before=hashlib.sha256(original.read_bytes()).hexdigest()
 watched=[original,*sorted((runtime/'cf').glob('*.so'))]
 identities={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in watched}
 try:
  expected=native();(output/'native.json').write_text(json.dumps(expected,indent=2)+'\n')
  with tempfile.TemporaryDirectory(prefix='apollo-counter-') as d:
   destination=Path(d)/'cpu1';shutil.copytree(runtime,destination)
   digest=write_image(destination/'cf/AS512-runtime.tsv')
   assert digest==expected['diagnostic_sha256']
   with (output/'core.log').open('w') as log:
    isolation=DiagnosticIsolation();core=isolation.start(destination,log)
    deadline=time.monotonic()+30
    while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
     if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Core startup failed')
     time.sleep(.1)
    bridge=Bridge();bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
    bridge.command('LVDC','input',0o72,(1<<25)-1)
    bridge.command('LVDC','resolver_enable',0,2)
    for bank in range(6):bridge.command('LVDC','resolver_sample',bank,(((bank+1)*100)<<14)|((bank+1)*100))
    bridge.command('LVDC','wire_enable')
    actual=copy.deepcopy(bridge.command('LVDC','step',1,2)['state'])
    for key in ('cycles','pc','a','q','instructions','output_writes','failure','last_instruction','pio_channel'):
     if actual[key]!=expected['state'][key]:raise ValueError('LVDC divergence: '+key)
    frames=[]
    for _ in range(1025):
     state=bridge.command('LVDC','wire_pop')
     if not state['wire_available']:break
     frames.append(dict(address=state['wire_address'],value=state['wire_value'],cycle=state['wire_cycle'],sequence=state['wire_sequence']))
    else:raise ValueError('Counter diagnostic did not terminate')
    if frames!=expected['frames']:raise ValueError('Counter output mismatch')
    diagnostics=bridge.diagnostics()
    if diagnostics['commands_sent']!=diagnostics['commands_confirmed'] or diagnostics['recent_failures']:raise ValueError('Unconfirmed diagnostic command')
    report['diagnostics']=diagnostics
    report.update(passed=True,matched_output_frames=len(frames),diagnostic_sha256=digest,
      all_paused=all(s['paused'] and not s['fault'] for s in bridge.states.values()),isolation=isolation.evidence(core))
    report['passed'] &= report['all_paused']
    (output/'cfs-state.json').write_text(json.dumps(actual,indent=2)+'\n')
   bridge.close();bridge=None;stop_children([core]);core=None
 except Exception as error:report['error']=str(error)
 finally:
  if bridge:bridge.close()
  if core:stop_children([core])
  report['original_image_unchanged']=hashlib.sha256(original.read_bytes()).hexdigest()==before
  report['source_identity']=identities
  report['sources_unchanged']=identities=={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in watched}
  report['passed'] &= report['original_image_unchanged'] and report['sources_unchanged']
  (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
 return report
if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 r=run(a.runtime,a.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
