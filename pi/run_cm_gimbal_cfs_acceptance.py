"""Compare original CM gimbal warning/recovery behavior in native and cFS."""
import argparse,json
from c1_cfs_powered import CfsLmComputer
from cm_gimbal_acceptance import run
from run_lm_reference_clock_cfs_acceptance import run as isolated


def acceptance(computer):
    native=run()
    if not native['passed']:return dict(passed=False,native=native)
    actual=run(CfsLmComputer(computer.bridge,target='CM'))
    match=all(native[k]==actual.get(k) for k in ('checks','samples','output_frames','output_sha256'))
    return dict(passed=actual['passed'] and match,native_cfs_match=match,native=native,cfs=actual)


if __name__=='__main__':
    a=argparse.ArgumentParser()
    for k in ('runtime','build','output'):a.add_argument('--'+k,required=True)
    args=a.parse_args()
    result=isolated(args.runtime,args.output,acceptance,'cm_gimbal',args.build,prepare=False)
    print(json.dumps(dict(passed=result['passed'],error=result.get('error'))))
    raise SystemExit(not result['passed'])
