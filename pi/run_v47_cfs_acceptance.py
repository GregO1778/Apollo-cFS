"""Own an isolated Linux cFS runtime for the original V47/FP8 transfer test.

Requires exclusive loopback bridge ports; does not stop any existing console.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time
from isolated_cfs import DiagnosticIsolation
from cfs_console_service import stop_children
from v47_cfs_acceptance import execute,compare


def run(runtime,output):
    runtime=Path(runtime).resolve();output=Path(output).resolve()
    output.mkdir(parents=True,exist_ok=False)
    summary=dict(passed=False,full_navigation_initialization_validated=False)
    core=None
    def save(name,value):
        (output/name).write_text(json.dumps(value,indent=2)+'\n',encoding='utf-8')
    def progress(phase):
        save('progress.json',dict(phase=phase,wall_time=time.time()))
        print(phase,flush=True)
    try:
        progress('native acceptance')
        native=execute(native=True);save('native.json',native)
        if not native['passed']:raise ValueError('Native acceptance failed')
        summary['runtime_sha256']={str(p.relative_to(runtime)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in [runtime/'core-cpu1',*[runtime/'cf'/f'orig_{n}.so' for n in ('lm','cm','ags','lvdc','io')]]}
        isolation=DiagnosticIsolation()
        progress('starting isolated cFS')
        with (output/'core.log').open('w') as log:
            core=isolation.start(runtime,log)
            deadline=time.monotonic()+30
            while time.monotonic()<deadline:
                if core.poll() is not None:raise RuntimeError('cFS exited before becoming operational')
                if 'OPERATIONAL' in (output/'core.log').read_text(errors='replace'):break
                time.sleep(.1)
            else:raise TimeoutError('cFS did not become operational')
            summary['isolation']=isolation.evidence(core)
            progress('cFS acceptance')
            cfs=execute();save('cfs.json',cfs)
            if not cfs['passed']:raise ValueError('cFS acceptance failed: '+str(cfs.get('error',cfs.get('acceptance'))))
            summary['comparison']=compare(native,cfs)
            summary['assertions']=len(cfs['checks'])
            summary['transferred_words']=len(cfs['transfer_assessment']['received'])
            summary['data_consumed']=cfs['transfer_assessment']['data_consumed']
            summary['passed']=True
    except Exception as exc:
        summary.update(passed=False,error=str(exc))
    finally:
        try:
            if core is not None:
                stop_children([core])
                summary['core_stopped']=core.poll() is not None
                summary['core_exit_code']=core.returncode
                summary['passed'] &= summary['core_stopped']
        except Exception as exc:summary.update(passed=False,cleanup_error=str(exc))
        save('summary.json',summary)
        progress('complete' if summary['passed'] else 'failed')
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runtime',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
    a=p.parse_args()
    import signal
    def terminate(signum,frame):
        raise RuntimeError('Acceptance interrupted by signal '+str(signum))
    signal.signal(signal.SIGTERM,terminate)
    r=run(a.runtime,a.output)
    print(json.dumps(r,indent=2))
    raise SystemExit(0 if r['passed'] else 1)
