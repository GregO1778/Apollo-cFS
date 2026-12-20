"""Isolated cFS replay of native original-program fine resolver acceptance."""
import argparse
import json
import lvda_resolver_acceptance
from run_lvdc_flight_startup_cfs_acceptance import run


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--runtime',required=True);p.add_argument('--output',required=True)
    a=p.parse_args();r=run(a.runtime,a.output,lvda_resolver_acceptance)
    print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
