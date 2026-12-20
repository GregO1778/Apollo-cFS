"""Load the reviewed final reference subset using original cFS P27/V73."""
import argparse
import json
from lm_reference_load import initialize
from run_lm_reference_clock_cfs_acceptance import run


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runtime',required=True);p.add_argument('--output',required=True)
    p.add_argument('--build',required=True,help='Build with read-only erasable operation 22')
    a=p.parse_args();r=run(a.runtime,a.output,initialize,'reference_load',a.build)
    print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
