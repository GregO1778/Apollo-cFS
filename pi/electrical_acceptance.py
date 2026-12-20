"""Compare ordered electrical adapter outputs in native and cFS original engines.

This short functional bench does not qualify a full spacecraft harness.
"""
import argparse,json,hashlib
from pathlib import Path
from spacecraft_controls import rhc_events
NAMES={'LM':'Luminary210','CM':'Artemis072','AGS':'FP8','LVDC':'AS512'}
PORTS={'LM':0o31,'CM':0o31,'AGS':4,'LVDC':0o10}

def run(native=False):
 report=dict(passed=False,full_spacecraft_interfaces_validated=False,frames={n:[] for n in NAMES},contacts={},quantum_seconds=.02,duration_seconds=.2)
 sessions={};bridge=None
 try:
  if native:
   from original_runtime import OriginalSession
   for n,p in NAMES.items():
    sessions[n]=OriginalSession();sessions[n].command(dict(command='load',program=p));sessions[n].command(dict(command='wire_enable'))
   def command(n,action,address=0,value=0):
    s=sessions[n]
    if action=='input_read':return s.command(dict(command='input_read',channel=address))['value']
    if action=='input_bit':return s.command(dict(command='input_bit',channel=address&511,bit=address>>9,level=value))['value']
    return s.command(dict(command='input',channel=address,value=value))
   def drain(n):return sessions[n].command(dict(command='wire_drain'))['frames']
  else:
   from cfs_vehicle import Bridge,check_barrier
   bridge=Bridge();bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
   if any(s['cycles'] for s in bridge.states.values()):raise ValueError('Fresh paused runtime required')
   for n in NAMES:bridge.command(n,'wire_enable')
   def command(n,action,address=0,value=0):
    s=bridge.command(n,action,address,value)
    return s['input_read'] if action=='input_read' else None
   def drain(n):
    frames=[]
    for _ in range(4097):
     s=bridge.command(n,'wire_pop')
     if not s['wire_available']:return frames
     frames.append(dict(address=s['wire_address'],value=s['wire_value'],cycle=s['wire_cycle'],sequence=s['wire_sequence']))
    raise ValueError('Unbounded output stream')
  for n in NAMES:
   port=PORTS[n];before=command(n,'input_read',port)
   command(n,'input_bit',(5<<9)|port,1-((before>>5)&1));after=command(n,'input_read',port)
   if after!=before^32:raise ValueError('Contact overwrote other signals')
   command(n,'input_bit',(5<<9)|port,(before>>5)&1)
   restored=command(n,'input_read',port)
   if restored!=before:raise ValueError('Contact did not restore')
   report['contacts'][n]=dict(port=port,before=before,after=after,restored=restored)
  for e in rhc_events(0,roll=-20,pitch=10,yaw=5):command('LM',e['action'],e['address'],e['value'])
  for sequence in range(1,11):
   for n in NAMES:
    if native:sessions[n].command(dict(command='synchronize',seconds=.02))
    else:bridge.command(n,'step',sequence,2)
   if not native:check_barrier(bridge.states,sequence)
   for n in NAMES:report['frames'][n]+=drain(n)
  for n,frames in report['frames'].items():
   if not frames or [f['sequence'] for f in frames]!=list(range(1,len(frames)+1)):raise ValueError(n+': missing/reordered outputs')
   if [f['cycle'] for f in frames]!=sorted(f['cycle'] for f in frames):raise ValueError(n+': regressed cycle')
  report['passed']=True
 except Exception as exc:report['error']=str(exc)
 finally:
  for s in sessions.values():s.close()
  if bridge:
   errors=[]
   for n in NAMES:
    try:bridge.command(n,'pause')
    except Exception as exc:errors.append(n+': '+str(exc))
   report['all_computers_paused']=not errors and len(bridge.states)==4 and all(s['paused'] for s in bridge.states.values())
   report['final_computers']=bridge.states
   if errors:report['cleanup_errors']=errors
   report['passed'] &= report['all_computers_paused'];bridge.close()
 return report

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--native',action='store_true');p.add_argument('--compare',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 expected=json.loads(a.compare.read_text()) if a.compare else None
 if expected is not None and not expected.get('passed'):raise ValueError('Expected trace must have passed')
 r=run(a.native)
 if expected is not None:
  r['native_comparison']={k:r[k]==expected[k] for k in ('frames','contacts')};r['passed'] &= all(r['native_comparison'].values());r['reference_sha256']=hashlib.sha256(a.compare.read_bytes()).hexdigest()
 a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n')
 print('PASS: electrical adapter acceptance' if r['passed'] else 'FAIL: '+r.get('error','Trace mismatch'));return 0 if r['passed'] else 1
if __name__=='__main__':raise SystemExit(main())
