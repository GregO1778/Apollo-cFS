"""Compare mission event observables with source-verified historical checkpoints."""
import argparse
import hashlib
import json
import math
from pathlib import Path

METRICS=('seconds','altitude_m','speed_m_s','flight_path_deg')

def verify_source(reference,path):
    expected=reference.get('sha256')
    actual=hashlib.sha256(Path(path).read_bytes()).hexdigest()
    if not isinstance(expected,str) or actual!=expected:raise ValueError('Archived historical source hash mismatch')
    return actual

def validate_events(rows, *, allow_empty=False):
    if not isinstance(rows,list) or (not rows and not allow_empty):
        raise ValueError('Nonempty reference events required')
    result={}
    for row in rows:
        if not isinstance(row,dict) or not isinstance(row.get('event'),str) or not row['event'].strip() or row['event'] in result:
            raise ValueError('Invalid or duplicate event')
        for key in METRICS:
            if type(row.get(key)) not in (int,float) or not math.isfinite(row[key]):
                raise ValueError('Invalid event '+key)
        if row['seconds']<0 or row['speed_m_s']<0 or abs(row['flight_path_deg'])>90:
            raise ValueError('Event outside physical scalar domain')
        result[row['event']]=row
    return result

def compare(reference,run):
    for key in ('mission','epoch','altitude_reference','velocity_reference'):
        if not reference.get(key) or reference[key]!=run.get(key):raise ValueError('Missing or incompatible '+key)
    tolerances=run.get('tolerances');basis=run.get('tolerance_basis')
    if not basis or not isinstance(tolerances,dict):raise ValueError('Supply independent tolerances and their justification')
    if not isinstance(basis,str) or not basis.strip():raise ValueError('Tolerance basis must be text')
    if not isinstance(reference.get('source'),str) or not reference['source'].strip():raise ValueError('Reference source required')
    expected=validate_events(reference.get('events'))
    metrics=METRICS
    for k in metrics:
        if type(tolerances.get(k)) not in (int,float) or not math.isfinite(tolerances[k]) or tolerances[k]<0:raise ValueError('Invalid '+k+' tolerance')
    actual=validate_events(run.get('events'),allow_empty=True)
    checks=[]
    for r in expected.values():
        name=r['event']
        if name not in actual:checks.append({'event':name,'passed':False,'reason':'Not simulated'});continue
        residuals={k:actual[name][k]-r[k] for k in metrics}
        errors={k:abs(residuals[k]) for k in metrics}
        checks.append({'event':name,'errors':errors,'residuals':residuals,'passed':all(errors[k]<=tolerances[k] for k in metrics)})
    return {'comparison_passed':bool(checks) and all(c['passed'] for c in checks),'full_mission_validated':False,
            'historical_execution_verified':False,
            'scope':'Scalar checkpoint comparison only; does not verify execution or initialization',
            'unmatched_run_events':sorted(set(actual)-set(expected)),
            'tolerances':tolerances,'tolerance_basis':basis,'source':reference['source'],'checks':checks}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,default=Path('historical-comparison.json'));a=p.parse_args()
    reference=Path(__file__).parent/'references/apollo17-checkpoints.json'
    try:
        reference_data=json.loads(reference.read_text(encoding='utf-8'))
        source_hash=verify_source(reference_data,reference.parent/'Apollo17-mission-report.pdf')
        r=compare(reference_data,json.loads(a.run.read_text(encoding='utf-8')))
        r['archived_source_sha256']=source_hash
        r['input_sha256']={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in (reference,a.run)}
    except (OSError,ValueError) as exc:r={'comparison_passed':False,'full_mission_validated':False,'error':str(exc)}
    a.output.write_text(json.dumps(r,indent=2)+'\n',encoding='utf-8');print(json.dumps(r));return 0 if r['comparison_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
