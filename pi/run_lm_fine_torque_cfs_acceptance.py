"""Isolated original cFS acceptance of fine torquing and platform feedback."""
import argparse
import json
from lm_fine_torque_acceptance import run as acceptance
from run_lm_reference_clock_cfs_acceptance import run

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('runtime','output','build'):p.add_argument('--'+name,required=True)
    a=p.parse_args()
    report=run(a.runtime,a.output,acceptance,'fine_torque',a.build,prepare=False)
    print(json.dumps(dict(passed=report['passed'],error=report.get('error'),diagnostics=report.get('diagnostics')),indent=2))
    raise SystemExit(0 if report['passed'] else 1)
