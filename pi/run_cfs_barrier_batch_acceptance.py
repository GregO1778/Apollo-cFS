import argparse,hashlib,json,time
from pathlib import Path
from cfs_barrier_batch import step_all
from cfs_vehicle import check_barrier
from original_cfs_client import TARGETS
from run_lm_reference_clock_cfs_acceptance import run

def main(runtime,build,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=False);results={}
    for batched in (False,True):
        def execute(computer):
            bridge=computer.bridge;digest=hashlib.sha256();start=time.monotonic()
            check_barrier(bridge.states,0)
            for i in range(1,101):
                if batched:step_all(bridge,i)
                else:
                    for name in TARGETS:bridge.command(name,'step',i,2)
                    check_barrier(bridge.states,i)
                sample={n:{k:bridge.states[n][k] for k in ('cycles','paused','fault','command_count','rejected_commands','step_sequence','last_operation','last_address','last_value','state')} for n in TARGETS}
                digest.update(json.dumps(sample,sort_keys=True,separators=(',',':')).encode())
            return dict(passed=True,boundaries=100,sha256=digest.hexdigest(),wall_seconds=time.monotonic()-start)
        name='batched' if batched else 'serial'
        results[name]=run(runtime,out/name,initializer=execute,result_name='barriers',build=build,prepare=False)
    checks=dict(serial=results['serial']['passed'],batched=results['batched']['passed'])
    if all(checks.values()):checks['every_boundary_equal']=results['serial']['barriers']['sha256']==results['batched']['barriers']['sha256']
    report=dict(passed=all(checks.values()),checks=checks,scope='100 unchanged-original cFS four-computer boundaries; all per-command acknowledgements retained')
    (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report));return report
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();raise SystemExit(not main(a.runtime,a.build,a.output)['passed'])
