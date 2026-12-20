"""Compare explicitly compatible trajectory samples. No implicit frame conversion."""
import argparse
import hashlib
import json
import math
from pathlib import Path

def compare(reference,run):
    for field in ('reference_body','frame','epoch','units'):
        if not reference.get(field) or reference[field]!=run.get(field):raise ValueError('Missing or different '+field)
    if reference['units']!={'time':'s','position':'m','velocity':'m/s'}:raise ValueError('Only explicit SI units supported')
    if not reference.get('source') or not reference.get('tolerance_basis'):raise ValueError('Reference provenance and tolerance basis required')
    tolerance=reference.get('tolerances',{})
    for key in ('position_m','velocity_m_s'):
        if type(tolerance.get(key)) not in (int,float) or not math.isfinite(tolerance[key]) or tolerance[key]<0:raise ValueError('Invalid tolerance')
    def samples(document):
        rows=document.get('samples')
        if not isinstance(rows,list) or not rows:raise ValueError('Nonempty samples required')
        out={};previous=-math.inf
        for row in rows:
            t=row.get('seconds')
            if type(t) not in (int,float) or not math.isfinite(t) or t<=previous:raise ValueError('Times must be finite and strictly increasing')
            for field in ('position_m','velocity_m_s'):
                v=row.get(field)
                if not isinstance(v,list) or len(v)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in v):raise ValueError('Invalid '+field)
            previous=t;out[t]=row
        return out
    expected=samples(reference);actual=samples(run);checks=[]
    for t,row in expected.items():
        if t not in actual:checks.append({'seconds':t,'passed':False,'reason':'Missing exact-time sample'});continue
        errors={field:math.dist(row[field],actual[t][field]) for field in ('position_m','velocity_m_s')}
        checks.append({'seconds':t,'errors':errors,'passed':all(errors[k]<=tolerance[k] for k in errors)})
    return {'comparison_passed':all(x['passed'] for x in checks),'full_mission_validated':False,
            'source':reference['source'],'tolerance_basis':reference['tolerance_basis'],'checks':checks}

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('reference',type=Path);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,default=Path('trajectory-comparison.json'));a=p.parse_args()
    try:
        r=compare(json.loads(a.reference.read_text()),json.loads(a.run.read_text()))
        r['input_sha256']={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in (a.reference,a.run)}
    except (ValueError,OSError) as exc:r={'comparison_passed':False,'full_mission_validated':False,'error':str(exc)}
    a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r));return 0 if r['comparison_passed'] else 1

if __name__=='__main__':raise SystemExit(main())
