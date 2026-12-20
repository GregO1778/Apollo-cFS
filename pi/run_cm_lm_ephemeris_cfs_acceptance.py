"""Isolated native/cFS equality for paired AGC contact/feedback adapters."""
import argparse,json
from c1_cfs_powered import CfsLmComputer
from cm_lm_adapter_acceptance import run
from run_lm_reference_clock_cfs_acceptance import run as isolated

def fixture():
    return dict(frame='Common synthetic Moon-centered inertial frame',epoch='Simulation clock zero',
        provenance='Linear moving-body engineering fixture, not historical ephemerides',
        bodies=[dict(name='synthetic external body',mu_m3_s2=3.986e14,
            records=[dict(seconds=t,position_m=[384400000.,1000*t,0.],velocity_m_s=[0.,1000.,0.]) for t in (0.,200.)])])

def acceptance(lm):
    expected=run(third_body_ephemeris=fixture())
    if not expected['passed']:return dict(passed=False,native=expected)
    cm=CfsLmComputer(lm.bridge,'CM');actual=run(cm,lm,third_body_ephemeris=fixture())
    keys=('checks','samples','cm','lm','joint','ags')
    comparisons={k:expected[k]==actual.get(k) for k in keys}
    for key in ('navigation','output_sha256','boundaries','cm_cycles','lm_cycles'):
        comparisons[key]=expected['link'][key]==actual['link'].get(key)
    comparisons['cfs_ags_control_connected']=actual['link']['ags_control_sample']['source']=='cfs'
    return dict(passed=actual['passed'] and all(comparisons.values()),comparisons=comparisons,
                native=expected,cfs=actual,original_guided_rendezvous=False,historical_flight_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    a=p.parse_args();result=isolated(a.runtime,a.output,acceptance,'paired_ephemeris',a.build,prepare=False)
    print(json.dumps(dict(passed=result['passed'],error=result.get('error'))));raise SystemExit(not result['passed'])
