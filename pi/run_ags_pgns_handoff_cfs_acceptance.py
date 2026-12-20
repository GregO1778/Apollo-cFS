"""Initialized original FP8 abort, physical ullage and power-fault acceptance."""
import argparse,json
from pathlib import Path
from ags_qualified_initialization import Session
from ags_powered_abort import execute
from run_lm_reference_clock_cfs_acceptance import run


def flight(bridge=None,case='nominal'):
    session=Session(bridge);initialization=session.initialize()
    if not initialization['passed']:return dict(passed=False,initialization=initialization)
    result=execute(session,initialization,case=case,return_pgns=True)
    return dict(passed=result['passed'],initialization=initialization,flight=result)


RECOVERY=('ces-power-interrupted','atca-power-interrupted','ces-interrupted-cancelled',
          'operating-manual-power-recovery','pressure-loss-after-ignition')

def main(runtime,build,output,*,recovery=False):
    out=Path(output);out.mkdir(parents=True,exist_ok=False);cases={}
    for case in (RECOVERY if recovery else ('nominal','no-ullage','failed-ascent-power')):
        directory=out/case;directory.mkdir()
        native=flight(case=case);(directory/'native.json').write_text(json.dumps(native,indent=2)+'\n')
        if not native['passed']:raise ValueError('Native abort failed: '+case)
        actual=run(runtime,directory/'cfs',initializer=lambda c:flight(c.bridge,case),result_name='abort',build=build,prepare=False)
        checks=dict(native=native['passed'],cfs=actual['passed'])
        if actual['passed']:
            checks['all_flight_samples']=native['flight']==actual['abort']['flight']
            checks['navigation']=native['initialization']['navigation']==actual['abort']['initialization']['navigation']
            checks['alignment']=native['initialization']['matrix']==actual['abort']['initialization']['matrix']
            checks['flight_checks']=all(native['flight']['checks'].values())
            checks['navigation_checks']=all(native['initialization']['checks'].values())
        cases[case]=dict(passed=all(checks.values()),checks=checks)
        (out/'summary.json').write_text(json.dumps(dict(passed=False,cases=cases),indent=2)+'\n')
        print(case,json.dumps(cases[case]),flush=True)
    result=dict(passed=all(x['passed'] for x in cases.values()),cases=cases,historical_trajectory_validated=False,
                scope='Original navigation-qualified synthetic powered abort, physical ullage, power transfer and crew cutoff and return to PGNS; orbital target acquisition not claimed')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');return result
if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    p.add_argument('--recovery',action='store_true')
    a=p.parse_args();r=main(a.runtime,a.build,a.output,recovery=a.recovery);raise SystemExit(not r['passed'])
