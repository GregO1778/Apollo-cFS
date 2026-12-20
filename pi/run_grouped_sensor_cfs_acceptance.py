"""Check grouped cFS CDU/PIPA delivery against original individual native pulses."""
import json,hashlib
from pathlib import Path
from contextlib import ExitStack
from isolated_agc import IsolatedAgc
from c1_cfs_powered import CfsLmComputer
from cm_approach_parity import machine_state
from guidance_pulse_delivery import deliver
from run_lm_reference_clock_cfs_acceptance import run as isolated

def exercise(bridge=None):
 with ExitStack() as stack:
  computers={};hashes={name:hashlib.sha256() for name in ('CM','LM')};frames={name:0 for name in hashes}
  for name,program in (('CM','Artemis072'),('LM','Luminary210')):
   c=IsolatedAgc(program) if bridge is None else CfsLmComputer(bridge,name)
   if bridge is None:stack.callback(c.close)
   else:c.parallel_barriers=True;c.bulk_sensor_feedback=True;c.bulk_wire_capture=True
   c.command(dict(command='wire_enable'));computers[name]=c
  def advance():
   computers['CM'].advance(.02,ceil_boundary=True)
   if bridge is None:computers['LM'].advance(.02,ceil_boundary=True)
   else:computers['LM'].sequence=computers['CM'].sequence
   for name,c in computers.items():
    for row in c.command(dict(command='wire_drain'))['frames']:
     hashes[name].update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode());frames[name]+=1
  for _ in range(100):advance()
  samples=[];expected={name:computers[name].status()['sensors']['cdu'][:] for name in computers};checks={}
  for index,count in enumerate((64,-32,127,-128,1,-1,0)):
   for name,c in computers.items():
    for axis in range(3):
     n=count if axis!=1 else -count;deliver(c,0o32+axis,n,0o21,0o23);expected[name][axis]=(expected[name][axis]+n)%32768
    deliver(c,0o37,(1001 if index%2==0 else -1001),0,2)
   advance()
   # A 128-pulse burst can retain its last fast-CDU pulse at the rounded
   # 20 ms CPU boundary. Preserve that transient, then verify the drained
   # count at the following boundary without adding or clearing pulses.
   transient={name:machine_state(c.status()) for name,c in computers.items()}
   advance()
   row={'delivery_boundary':transient}
   for name,c in computers.items():
    state=c.status();checks[f'{name}.cdu.{index}']=state['sensors']['cdu']==expected[name]
    row[name]=dict(state=machine_state(state),counter_words=[c.lib.cpu_memory(0,a) for a in range(0o32,0o42)])
   samples.append(row)
  return dict(passed=all(checks.values()),checks=checks,samples=samples,wire_sha256={k:h.hexdigest() for k,h in hashes.items()},wire_frames=frames)

def main(runtime,build,output):
 out=Path(output);out.mkdir(exist_ok=False);native=exercise();(out/'native.json').write_text(json.dumps(native,indent=2))
 if not native['passed']:raise ValueError('Native pulse-count gate failed')
 actual=isolated(runtime,out/'cfs',initializer=lambda c:exercise(c.bridge),result_name='pulses',build=build,prepare=False)
 checks=dict(cfs_run=actual['passed'])
 if actual['passed']:checks.update({k:v==actual['pulses'][k] for k,v in native.items()})
 report=dict(passed=all(checks.values()),checks=checks,error=actual.get('error'),diagnostics=actual.get('diagnostics'),historical_validation=False)
 (out/'summary.json').write_text(json.dumps(report,indent=2));return report
