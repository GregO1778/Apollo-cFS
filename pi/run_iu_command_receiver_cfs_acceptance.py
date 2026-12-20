"""Isolated native/cFS decoded IU command receiver and PIO reset acceptance."""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import time
from cfs_console_service import stop_children
from cfs_vehicle import Bridge, check_barrier
from isolated_cfs import DiagnosticIsolation
from iu_command_receiver_acceptance import write_harness, native, exercise


def run(runtime,build,output):
    runtime=Path(runtime).resolve();build=Path(build).resolve();output=Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    modules={name:build/'native/default_cpu1/apps'/name/(name+'.so') for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')}
    watched=[runtime/'cf/AS512-runtime.tsv',*[runtime/'cf'/(n+'.so') for n in modules],*modules.values()]
    def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in watched}
    before=hashes();report=dict(passed=False,full_launch_validated=False,physical_delay_line_validated=False)
    try:
        profile=output/'command-receiver.tsv';report['profile']=write_harness(profile);expected=native(profile)
        with tempfile.TemporaryDirectory(prefix='apollo-interrupt-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            shutil.copyfile(profile,destination/'cf/AS512-runtime.tsv')
            for name,path in modules.items():shutil.copyfile(path,destination/'cf'/(name+'.so'))
            with (output/'core.log').open('w') as log,ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log)
                cleanup.callback(stop_children,[core]);deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close)
                bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                sequence=0
                def command(action,address,value):return bridge.command('LVDC',action,address,value)
                def step():
                    nonlocal sequence
                    sequence+=1
                    for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',sequence,2)
                    check_barrier(bridge.states,sequence)
                def drain():
                    rows=[]
                    for _ in range(8192):
                        r=bridge.command('LVDC','wire_pop')
                        if not r['wire_available']:return rows
                        rows.append(dict(sequence=r['wire_sequence'],cycle=r['wire_cycle'],address=r['wire_address'],value=r['wire_value']))
                    raise ValueError('Unbounded wire queue')
                actual=exercise(command,step,drain,lambda:bridge.states['LVDC']['state'])
                diagnostics=bridge.diagnostics()
                report.update(passed=expected['passed'] and actual==expected
                              and bridge.states['LVDC']['cycles']==expected['cycles']
                              and diagnostics['commands_sent']==diagnostics['commands_confirmed']
                              and not diagnostics['recent_failures'],
                              native=expected,cfs=actual,diagnostics=diagnostics,
                              isolation=isolation.evidence(core),final_computers=bridge.states)
    except Exception as error:report['error']=str(error)
    finally:
        report['source_identity']=before;report['sources_unchanged']=before==hashes()
        report['passed'] &= report['sources_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('runtime','build','output'):p.add_argument('--'+name,required=True)
    a=p.parse_args();r=run(a.runtime,a.build,a.output)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'),diagnostics=r.get('diagnostics')),indent=2))
    raise SystemExit(not r['passed'])
