"""Original AS-512 single-axis control rig through isolated four-computer cFS barriers."""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import time
from cfs_console_service import stop_children
from cfs_vehicle import Bridge,check_barrier
from isolated_cfs import DiagnosticIsolation
from saturn_sequence_acceptance import STAGE_MASK
import saturn_control_acceptance as acceptance


def run(runtime,build,output,axis="pitch"):
    runtime=Path(runtime).resolve();build=Path(build).resolve();output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    modules={name:build/'native/default_cpu1/apps'/name/(name+'.so') for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io')}
    watched=[runtime/'cf/AS512-runtime.tsv',*[runtime/'cf'/(n+'.so') for n in modules],*modules.values()]
    def hashes():return {str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in watched}
    before=hashes();report=dict(passed=False,full_launch_validated=False,as512_calibration_verified=False)
    try:
        expected=acceptance.run(output/'native.json',axis)
        if not expected['passed']:raise ValueError('Native pitch control failed')
        with tempfile.TemporaryDirectory(prefix='apollo-pitch-cfs-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            shutil.copyfile(output/'native.tsv',destination/'cf/AS512-runtime.tsv')
            for name,path in modules.items():shutil.copyfile(path,destination/'cf'/(name+'.so'))
            with (output/'core.log').open('w') as log,ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log)
                cleanup.callback(stop_children,[core]);deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close)
                bridge.wait(lambda:len(bridge.states)==4);check_barrier(bridge.states,0)
                bridge.command('LVDC','selector_enable',0,STAGE_MASK);bridge.command('LVDC','wire_enable')
                def input_word(port,word):bridge.command('LVDC','input',port,word)
                def advance(sequence):
                    for name in ('LM','CM','AGS','LVDC'):bridge.command(name,'step',sequence,2)
                    check_barrier(bridge.states,sequence)
                    count=bridge.states['LVDC']['state']['selector']['pending_events']
                    if type(count) is not int or not 0<=count<=1024:raise ValueError('Invalid selector queue')
                    for _ in range(count):
                        if not bridge.command('LVDC','selector_pop')['wire_available']:raise ValueError('Missing selector event')
                def drain():
                    frames=[]
                    for _ in range(8192):
                        p=bridge.command('LVDC','wire_pop')
                        if not p['wire_available']:return frames
                        frames.append(dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence']))
                    raise ValueError('Unbounded output stream')
                actual=acceptance.exercise(input_word,advance,drain,lambda:bridge.states['LVDC']['state'],axis=axis)
                diagnostics=bridge.diagnostics()
                checks=dict(frames_identical=actual['frames']==expected['frames'],inputs_identical=actual['inputs']==expected['inputs'],
                            plant_identical=actual['plant']==expected['plant'],samples_identical=actual['samples']==expected['samples'],
                            healthy=actual['healthy'],acknowledged=diagnostics['commands_sent']==diagnostics['commands_confirmed'] and not diagnostics['recent_failures'])
                (output/'cfs.json').write_text(json.dumps(actual,indent=2)+'\n')
                report.update(passed=all(checks.values()),axis=axis,checks=checks,matched_frames=len(actual['frames']),
                              final_angle_rad=actual['final_angle_rad'],diagnostics=diagnostics,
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
    p.add_argument("--axis",choices=("roll","pitch","yaw"),default="pitch")
    a=p.parse_args();r=run(a.runtime,a.build,a.output,a.axis)
    print(json.dumps({k:v for k,v in r.items() if k not in ('source_identity','final_computers')},indent=2));raise SystemExit(not r['passed'])
