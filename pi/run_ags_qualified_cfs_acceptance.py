"""Original FP8 high-orbit initialization, alignment and native/cFS equality."""
import argparse,json
from pathlib import Path
from ags_qualified_initialization import Session
from run_lm_reference_clock_cfs_acceptance import run


def main(runtime,build,output):
    out=Path(output);out.mkdir(parents=True,exist_ok=False)
    native=Session().initialize()
    (out/'native.json').write_text(json.dumps(native,indent=2)+'\n')
    if not native['passed']:raise ValueError('Native qualification failed')
    actual=run(runtime,out/'cfs',initializer=lambda c:Session(c.bridge).initialize(),
               result_name='qualification',build=build,prepare=False)
    checks=dict(native=native['passed'],cfs=actual['passed'])
    if actual['passed']:
        q=actual['qualification']
        for key in ('matrix','modes','navigation','elapsed_seconds'):
            checks[key]=q[key]==native[key]
        checks['receiver_history']=q['initialization']['receiver_history']==native['initialization']['receiver_history']
        checks['transport']=q['initialization']['navigation']==native['initialization']['navigation']
    result=dict(passed=all(checks.values()),checks=checks,powered_abort_validated=False,
                historical_trajectory_validated=False)
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();r=main(a.runtime,a.build,a.output);print(json.dumps(r),flush=True);raise SystemExit(not r['passed'])
