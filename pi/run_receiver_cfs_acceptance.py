"""Repeatable original FP8 receiver edge-case comparisons in isolated Linux cFS."""
import argparse,json,time
from pathlib import Path
from isolated_cfs import DiagnosticIsolation
from cfs_console_service import stop_children
from cfs_procedure import run
from navigation_receiver_cases import cases
from validate_navigation_receiver import run as native_run

def execute(runtime,output):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    report=dict(passed=False,cases={},full_navigation_initialization_validated=False)
    try:
        for name,p in cases().items():
            core=None;item=dict(passed=False)
            try:
                native=native_run(p)
                if not native['passed']:raise ValueError('Native case failed: '+str(native.get('error')))
                with (output/(name+'-core.log')).open('w') as log:
                    isolation=DiagnosticIsolation();core=isolation.start(Path(runtime),log)
                    deadline=time.monotonic()+30
                    while time.monotonic()<deadline:
                        if core.poll() is not None:raise RuntimeError('Core exited')
                        if 'OPERATIONAL' in (output/(name+'-core.log')).read_text(errors='replace'):break
                        time.sleep(.1)
                    else:raise TimeoutError('Core startup timed out')
                    cfs=run(p)
                    item.update(native=native,cfs=cfs,isolation=isolation.evidence(core))
                    if not cfs['passed']:raise ValueError('cFS case failed: '+str(cfs.get('error')))
                    if native['procedure_sha256']!=cfs['procedure_sha256']:raise ValueError('Procedure differs')
                    if native['final_receiver']!=cfs['final_computers']['AGS']['state']['navigation_initialization']:
                        raise ValueError('Final original FP8 receiver state differs')
                    item['passed']=True
            except Exception as exc:item['error']=str(exc)
            finally:
                if core is not None:
                    stop_children([core]);item['core_stopped']=core.poll() is not None
                    item['passed'] &= item['core_stopped']
                report['cases'][name]=item
                (output/(name+'.json')).write_text(json.dumps(item,indent=2)+'\n')
            print(name,item['passed'],flush=True)
            if not item['passed']:break
        report['passed']=len(report['cases'])==len(cases()) and all(x['passed'] for x in report['cases'].values())
    finally:
        (output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runtime',required=True);p.add_argument('--output',required=True)
    a=p.parse_args()
    import signal
    def terminate(signum,frame):raise RuntimeError('Acceptance interrupted by signal '+str(signum))
    signal.signal(signal.SIGTERM,terminate)
    raise SystemExit(0 if execute(a.runtime,a.output)['passed'] else 1)
