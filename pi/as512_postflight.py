"""Independent AS-512 event/state comparison, not a full-flight qualification."""
import argparse
import hashlib
import json
import math
from pathlib import Path
ROOT=Path(__file__).resolve().parent
CATALOG_SHA256='c2354c35f7210b51d34f7b383010194a6fa63c90a575c08e4b37c2fcb372b0c1'


def references():
    raw=(ROOT/'references/as512-postflight-checkpoints.json').read_bytes()
    if hashlib.sha256(raw).hexdigest()!=CATALOG_SHA256:
        raise ValueError('Postflight checkpoint catalog changed without source review')
    data=json.loads(raw)
    if hashlib.sha256((ROOT/'references'/data['source_file']).read_bytes()).hexdigest()!=data['source_sha256']:
        raise ValueError('Postflight source hash mismatch')
    return data


def finite(value, label, positive=False):
    if type(value) not in (int,float) or not math.isfinite(value) or (positive and value<=0):
        raise ValueError('Invalid '+label)
    return value


def compare(run, budget):
    source=references()
    if not isinstance(run,dict) or run.get('schema_version')!=1:
        raise ValueError('Explicit postflight comparison schema required')
    for field in ('range_time_zero_utc','altitude_reference','velocity_reference'):
        if run.get(field)!=source[field]:raise ValueError('Missing or incompatible '+field)
    if not isinstance(run.get('provenance'),str) or not run['provenance'].strip():
        raise ValueError('Run provenance required')
    keys={'event_time_s','state_time_s','altitude_m','speed_m_s','provenance'}
    if not isinstance(budget,dict) or set(budget)!=keys or not isinstance(budget['provenance'],str) or not budget['provenance'].strip():
        raise ValueError('Explicit comparison limits and provenance required')
    for k in keys-{'provenance'}:finite(budget[k],k,True)
    expected={e['name']:e for e in source['events']}
    events=run.get('events');states=run.get('states')
    if not isinstance(events,dict) or not isinstance(states,dict):raise ValueError('Named event and state records required')
    if set(events)-set(expected) or set(states)-{s['event'] for s in source['states']}:
        raise ValueError('Unknown event/state labels')
    results=[];missing=[]
    def check(name,field,value,reference,limit):
        finite(value,name+'.'+field)
        residual=value-reference
        results.append(dict(name=name,field=field,actual=value,reference=reference,
                            residual=residual,limit=limit,within_limit=abs(residual)<=limit))
    for name,e in expected.items():
        if name not in events:missing.append('event:'+name);continue
        check(name,'range_seconds',events[name],float(e['range_seconds']),budget['event_time_s'])
    for s in source['states']:
        name=s['event']
        if name not in states:missing.append('state:'+name);continue
        value=states[name]
        if not isinstance(value,dict) or set(value)!={'range_seconds','altitude_m','speed_m_s'}:
            raise ValueError('Complete state sample required: '+name)
        for field,limit in [('range_seconds','state_time_s'),('altitude_m','altitude_m'),('speed_m_s','speed_m_s')]:
            check(name,field,value[field],float(s[field]),budget[limit])
    return dict(comparison_passed=not missing and all(r['within_limit'] for r in results),
                missing=missing,comparisons=results,budget=budget,run_provenance=run['provenance'],
                reference_sha256=CATALOG_SHA256,source_sha256=source['source_sha256'],
                full_flight_validated=False,flight_calibration_verified=False,
                limitation='Checkpoint comparison only; supplied limits do not constitute an independently approved flight error budget')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',required=True,type=Path);p.add_argument('--budget',required=True,type=Path)
    p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    report=compare(json.loads(a.run.read_text()),json.loads(a.budget.read_text()))
    a.output.write_text(json.dumps(report,indent=2)+'\n')
    raise SystemExit(0 if report['comparison_passed'] else 1)
