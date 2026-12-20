"""Isolated Linux native/cFS equality for original Luminary coarse alignment."""
import argparse,json
from original_runtime import Computer
from lm_coarse_acceptance import run as procedure
from run_lm_reference_clock_cfs_acceptance import run

def acceptance(computer):
    expected=procedure(Computer('Luminary210'));actual=procedure(computer)
    return dict(passed=expected['passed'] and actual['passed'] and expected==actual,
                equal=expected==actual,native=expected,cfs=actual,historical_trajectory_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for name in ('runtime','output','build'):p.add_argument('--'+name,required=True)
    a=p.parse_args();r=run(a.runtime,a.output,acceptance,'coarse_alignment',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'),diagnostics=r.get('diagnostics'))));raise SystemExit(not r['passed'])
