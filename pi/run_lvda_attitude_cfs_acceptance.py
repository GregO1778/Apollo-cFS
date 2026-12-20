"""Verify original AS-512 ladder outputs across native/cFS execution.

Run in a private network namespace; IPC and runtime copies are isolated here.
This is interface acceptance, not a controlled Saturn launch.
"""
import argparse,copy,hashlib,json,shutil,tempfile,time
from pathlib import Path
from contextlib import ExitStack
from cfs_vehicle import Bridge,check_barrier
from cfs_console_service import stop_children
from isolated_cfs import DiagnosticIsolation
from lvda_attitude_acceptance import run as native
from lvda_attitude_commands import AttitudeCommands
from saturn_sequence_acceptance import write_profile,STAGE_MASK


def run(runtime,output):
    runtime=Path(runtime);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    source=runtime/'cf/AS512-runtime.tsv';before=hashlib.sha256(source.read_bytes()).hexdigest()
    core=bridge=None;report=dict(passed=False,full_launch_validated=False)
    try:
        expected=native(output/'native.json')
        if not expected['passed']:raise ValueError('Native ladder acceptance failed')
        isolation=DiagnosticIsolation()
        with tempfile.TemporaryDirectory(prefix='apollo-ladder-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            if write_profile(destination/'cf/AS512-runtime.tsv')!=expected['profile']:
                raise ValueError('Startup profile mismatch')
            with (output/'core.log').open('w') as log, ExitStack() as cleanup:
                core=isolation.start(destination,log)
                cleanup.callback(stop_children,[core])
                deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close)
                bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                bridge.command('LVDC','selector_enable',0,STAGE_MASK)
                bridge.command('LVDC','wire_enable')
                interface=AttitudeCommands();commands=[]
                for step in range(1500):
                    if step==900:bridge.command('LVDC','input_bit',(25<<9)|0o57,1)
                    for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',step+1,2)
                    check_barrier(bridge.states,step+1)
                    pending=bridge.states['LVDC']['state']['selector']['pending_events']
                    if type(pending) is not int or not 0<=pending<=1024:raise ValueError('Invalid selector queue')
                    for _ in range(pending):
                        if not bridge.command('LVDC','selector_pop')['wire_available']:raise ValueError('Missing selector output')
                    for _ in range(8192):
                        p=bridge.command('LVDC','wire_pop')
                        if not p['wire_available']:break
                        frame=dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence'])
                        axis=interface.consume(frame)
                        if axis=='clamp':raise ValueError('Original PIO172 clamp: healthy ladder acceptance failed')
                        if axis:commands.append(dict(**frame,axis=axis,radians=interface.channels[axis]['radians']))
                    else:raise ValueError('Unbounded wire drain')
                diagnostics=bridge.diagnostics()
                acks_ok=(diagnostics['commands_sent']==diagnostics['commands_confirmed']
                         and not diagnostics['recent_failures'])
                report.update(passed=acks_ok and commands==expected['commands'] and interface.snapshot()==expected['interface'],
                              acknowledgements_verified=acks_ok,
                              matched_commands=len(commands),interface=interface.snapshot(),
                              diagnostics=diagnostics,final_computers=copy.deepcopy(bridge.states),
                              isolation=isolation.evidence(core))
                (output/'cfs-commands.json').write_text(json.dumps(commands,indent=2)+'\n')
    except Exception as error:report['error']=str(error)
    finally:
        report['source_image_unchanged']=before==hashlib.sha256(source.read_bytes()).hexdigest()
        report['passed'] &= report['source_image_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.runtime,a.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
