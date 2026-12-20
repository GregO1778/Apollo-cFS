"""Reject healthy-looking runs which never complete original-controlled TLI.

These are discrete execution checks, separate from historical vector agreement.
A late selector cutoff cannot reclassify tank exhaustion as successful flight.
"""
import argparse,json,math
from pathlib import Path

def assess(record):
    checks={};issues=[]
    try:
        checks['healthy_run']=record.get('passed') is True and not record.get('error')
        # Preserve phase evidence from a faulted run without treating the
        # enclosing failure as a successful flight.
        evidence=record if 'plant' in record else record.get('validation_context',{})
        plant=evidence['plant'];prop=plant['propulsion'];stage=prop['stages']['SIVB']
        checks['healthy_plant']=plant.get('fault') is None and prop.get('fault') is None
        checks['healthy_navigation']=evidence.get('navigation',{}).get('fault') is None
        checks['two_original_starts']=stage['starts']==2 and len([e for e in prop['events'] if e['kind']=='engine_start' and e['stage']=='SIVB'])==2
        stops=stage['shutdowns']
        checks['two_original_cutoffs']=all(len([s for s in stops if s['burn_number']==n and s['reason']=='selector' and s['engines']==[0]])==1 for n in (1,2))
        checks['no_SIVB_exhaustion']=all(s['reason']!='propellant_exhaustion' for s in stops)
        checks['SIVB_reserves']=all(type(stage[k]) in (int,float) and math.isfinite(stage[k]) and stage[k]>0 for k in ('fuel','oxidizer'))
        checks['engine_off']=stage['commands']==[False] and max(stage['fractions'])<.01
        checks['physical_lower_releases']=all(not prop['stages'][n]['attached'] for n in ('SIC','SII')) and prop['aft_interstage_released']
        second=[s for s in stops if s['burn_number']==2 and s['reason']=='selector']
        checks['post_injection_coast']=bool(second) and plant['seconds']-second[-1]['seconds']>=10
        checks['source_identity_present']=bool(evidence.get('model_source_sha256')) and evidence.get('model_sources_unchanged',True) is True
    except (KeyError,TypeError,ValueError) as e:
        issues.append('Missing or invalid execution evidence: '+str(e));checks['complete_evidence']=False
    return dict(passed=bool(checks) and all(checks.values()) and not issues,checks=checks,issues=issues,
                run_error=record.get('error'),
                scope='Original-controlled parking/coast/restart/injection execution only',historical_trajectory_validated=False)

if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--record',type=Path,required=True);a.add_argument('--output',type=Path,required=True);p=a.parse_args()
    r=assess(json.loads(p.record.read_text()));p.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r));raise SystemExit(not r['passed'])
