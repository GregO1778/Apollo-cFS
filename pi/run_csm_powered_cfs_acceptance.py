"""Run original CM powered P40 maneuver in an isolated cFS runtime and native CPU."""
import argparse,json
from pathlib import Path
from c1_cfs_powered import CfsLmComputer
from csm_powered_acceptance import run as controls
from run_lm_reference_clock_cfs_acceptance import run as isolated

def acceptance(lm):
 native=controls(progress=lambda row:print('native',json.dumps(row),flush=True))
 if not native['passed']:return dict(passed=False,native=native)
 actual=controls(CfsLmComputer(lm.bridge,target='CM'),progress=lambda row:print('cFS',json.dumps(row),flush=True))
 matched=all(native[k]==actual.get(k) for k in ('plant','samples','output_frames','output_sha256','checks','transitions','measurements','loads'))
 return dict(passed=actual['passed'] and matched,native_cfs_match=matched,native=native,cfs=actual,historical_flight_validated=False)

if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--runtime',required=True);p.add_argument('--build',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 result=isolated(a.runtime,a.output,acceptance,'cm_powered',a.build,prepare=False)
 print(json.dumps(dict(passed=result['passed'],error=result.get('error'))));raise SystemExit(0 if result['passed'] else 1)
