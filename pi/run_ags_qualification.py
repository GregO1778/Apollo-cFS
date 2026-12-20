"""Run original AGS hardware qualification in an isolated native or cFS process."""
import argparse,json,gzip
from pathlib import Path
from run_lm_reference_clock_cfs_acceptance import run

def flight(case,bridge=None):
    if case=='calibrated':
        from ags_calibrated_handoff import execute
        from ags_calibrated_handoff_evidence import assess
        f=execute(bridge)
    elif case=='erased':
        from cold_physical_recovery import execute
        from cold_powered_flight import execute as powered
        from cold_powered_evidence import assess
        f=execute(bridge,flight_continuation=powered)
    elif case in ('loss-AGS','loss-LM'):
        from ags_transient_recovery import execute
        from guidance_core_fault import assess
        f=execute(bridge,core_fault=case[5:])
    elif case=='transient':
        from ags_transient_recovery import execute,assess
        f=execute(bridge)
    else:
        from ags_repeated_recovery import execute,CASES
        return execute(bridge,outages=CASES[case])
    if f['passed']:
        f['qualification']=assess(f)
        f['passed']=f['qualification']['passed']
    return f

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('case',choices=['loss-AGS','loss-LM','calibrated','erased','transient','mixed-repeat','upper-repeat','short-repeat'])
    for key in ('runtime','build','output'):p.add_argument('--'+key)
    a=p.parse_args()
    out=Path(a.output)
    if a.runtime:
        r=run(a.runtime,out,initializer=lambda c:flight(a.case,c.bridge),result_name='flight',build=a.build,prepare=False)
    else:
        out.mkdir(exist_ok=False)
        f=flight(a.case)
        r=dict(passed=f['passed'],flight=f)
        with gzip.open(out/'native.json.gz','xt') as dest:json.dump(r,dest,allow_nan=False)
    print(a.case,r['passed'],str(r.get('error',r.get('flight',{}).get('qualification')))[:400],flush=True)
    raise SystemExit(not r['passed'])
