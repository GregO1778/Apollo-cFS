"""Native/cFS equality for original-driven terminal docking mechanics."""
import argparse,json
from c1_cfs_powered import CfsLmComputer
from cm_docking_acceptance import run
from run_lm_reference_clock_cfs_acceptance import run as isolated


def acceptance(computer):
    expected=run()
    if not expected['passed']:return dict(passed=False,native=expected)
    actual=run(CfsLmComputer(computer.bridge,target='CM'))
    keys=('checks','samples','cm','passive_target','joint','output_frames','output_sha256','maximum_internal_moment_residual_nm')
    comparisons={k:expected[k]==actual.get(k) for k in keys}
    return dict(passed=actual['passed'] and all(comparisons.values()),native_cfs_match=all(comparisons.values()),
                comparisons=comparisons,native=expected,cfs=actual,historical_flight_validated=False,orbital_rendezvous_validated=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('runtime','build','output'):p.add_argument('--'+k,required=True)
    a=p.parse_args();r=isolated(a.runtime,a.output,acceptance,'cm_docking',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])
