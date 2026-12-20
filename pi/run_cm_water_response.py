"""Replay recorded contact through a bounded engineering heave estimate."""
import argparse,hashlib,json
from pathlib import Path
from cm_water_response import WaterResponse,estimated_configuration

def run(source):
    raw=Path(source).read_bytes();r=json.loads(raw)
    if r.get('passed') is not True or r.get('runtime_unchanged') is not True:raise ValueError('Passing native/cFS flight evidence with unchanged runtime required')
    pair=r['cm_entry_attitude'];results={}
    if pair.get('native_cfs_match') is not True:raise ValueError('Native/cFS flight equality required')
    for key in ('native','cfs'):
        contact=pair[key]['plant']['earth_landing']['impact'];p=WaterResponse(contact,estimated_configuration());samples=[p.snapshot()]
        for n in range(1,3001):
            p.advance(.02)
            if n in (50,100,250,500,1000,3000):samples.append(p.snapshot())
        results[key]=samples
    final=results['cfs'][-1]
    checks=dict(native_cfs_contact_replay_equal=results['native']==results['cfs'],
        energy_balance=abs(final['energy_balance_residual_j'])<.01,
        dissipative=final['dissipated_energy_j']>0,
        within_declared_depth=final['peak_depth_m']<final['configuration']['max_depth_m'])
    return dict(engineering_checks_passed=all(checks.values()),checks=checks,input_sha256=hashlib.sha256(raw).hexdigest(),
        samples=results['cfs'],historical_splashdown_validated=False,full_category_c_complete=False,
        scope='Offline upright calm-water heave estimate from verified contact; no coupled original-computer or six-axis postimpact continuation')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--source',required=True);p.add_argument('--output',required=True);a=p.parse_args()
    r=run(a.source);Path(a.output).write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(dict(engineering_checks_passed=r['engineering_checks_passed'],checks=r['checks'],final=r['samples'][-1])));raise SystemExit(not r['engineering_checks_passed'])
