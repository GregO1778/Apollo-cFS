"""Initialize the published LM simulation clock through original cFS P27/V73.

Caller supplies a private network namespace; this runner owns its disposable
runtime and private IPC. No production console or original image is changed.
"""
import argparse
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import time
from cfs_console_service import stop_children
from cfs_vehicle import Bridge
from c1_cfs_powered import CfsLmComputer
from c1_cfs_powered_runner import verify_flight_image
from isolated_cfs import DiagnosticIsolation
from lm_reference_epoch import initialize


def run(runtime,output,initializer=initialize,result_name='clock',build=None,prepare=True):
    runtime=Path(runtime);output=Path(output);output.mkdir(parents=True,exist_ok=False)
    def identity():
        return {p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                for p in (runtime/'cf').iterdir() if p.suffix in ('.bin','.tsv','.so')}
    before=identity();report=dict(passed=False,historical_trajectory_validated=False)
    bridge=None;module_sources={}
    try:
        verify_flight_image(before)
        with tempfile.TemporaryDirectory(prefix='apollo-reference-clock-') as temp:
            destination=Path(temp)/'cpu1';shutil.copytree(runtime,destination)
            if build is not None:
                for name in ('orig_lm','orig_cm','orig_ags','orig_lvdc','orig_io'):
                    source=Path(build)/'native/default_cpu1/apps'/name/(name+'.so')
                    module_sources[str(source)]=hashlib.sha256(source.read_bytes()).hexdigest()
                    shutil.copy2(source,destination/'cf'/source.name)
                report['tested_module_sha256']=module_sources
            with (output/'core.log').open('w') as log, ExitStack() as cleanup:
                isolation=DiagnosticIsolation();core=isolation.start(destination,log)
                cleanup.callback(stop_children,[core]);deadline=time.monotonic()+30
                while 'OPERATIONAL' not in (output/'core.log').read_text(errors='replace'):
                    if core.poll() is not None or time.monotonic()>deadline:raise RuntimeError('cFS startup failed')
                    time.sleep(.1)
                bridge=Bridge();cleanup.callback(bridge.close)
                bridge.wait(lambda:len(bridge.states)==4);computer=CfsLmComputer(bridge)
                if prepare:
                    computer.command(dict(command='step',seconds=2))
                    for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
                        computer.command(dict(command='key',key=key))
                clock=initializer(computer);diagnostics=bridge.diagnostics()
                report.update(passed=clock['passed'] and diagnostics['commands_sent']==diagnostics['commands_confirmed']
                              and not diagnostics['recent_failures'],diagnostics=diagnostics,
                              final_computers=bridge.states,isolation=isolation.evidence(core))
                report[result_name]=clock
    except Exception as error:
        report['error']=str(error)
        if bridge is not None:
            report['diagnostics']=bridge.diagnostics()
            report['final_computers']=bridge.states
    finally:
        report['runtime_identity']=before
        report['runtime_unchanged']=before==identity()
        report['build_modules_unchanged']=all(hashlib.sha256(Path(p).read_bytes()).hexdigest()==digest for p,digest in module_sources.items())
        report['passed'] &= report['runtime_unchanged'] and report['build_modules_unchanged']
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--runtime',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.runtime,a.output);print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
