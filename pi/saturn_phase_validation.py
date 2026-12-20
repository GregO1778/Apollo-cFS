"""SF-3 phase execution evidence; engineering-model acceptance, not calibration."""
import argparse,json,math,hashlib
from pathlib import Path
from saturn_injection_validation import assess as injection
from compare_saturn_record import comparison_evidence


def assess(record):
    base=injection(record);checks=dict(base['checks']);issues=list(base['issues']);phases={}
    def positive(x):return type(x) in (int,float) and math.isfinite(x) and x>0
    try:
        r,_=comparison_evidence(record);p=r['plant'];prop=p['propulsion'];prep=prop['start_preparation']
        cfg=prep['configuration'];events=prop['events'];stage=prop['stages']['SIVB']
        profile=r['profile']
        checks['preserved_original_image']=profile['archived_words']>0 and profile['archived_words']==profile['preserved_archived_words']
        starts=[e for e in events if e['kind']=='engine_start' and e['stage']=='SIVB']
        ready=[e for e in prep['events'] if e.get('kind')=='start_authorized']
        valves=[e for e in events if e['kind']=='ignition_valve_open' and e['stage']=='SIVB']
        stops=[next(e for e in stage['shutdowns'] if e['burn_number']==n and e['reason']=='selector') for n in (1,2)]
        checks['two_readiness_records']=len(ready)==len(starts)==len(valves)==2
        if not checks['two_readiness_records']:raise ValueError('Exactly two readiness/start/valve records required')
        checks['readiness_configuration_retained']=cfg==r['configuration']['propulsion']['start_preparation']
        checks['readiness_thresholds_valid']=all(positive(cfg[k]) and cfg[k]<=1 for k in ('minimum_settled','minimum_chill','minimum_charge','charge_per_start'))
        checks['settled_at_both_starts']=all(positive(e['settled']) and cfg['minimum_settled']<=e['settled']<=1 for e in ready)
        checks['chilled_at_both_starts']=all(len(e['chill'])==2 and all(positive(x) and cfg['minimum_chill']<=x<=1 for x in e['chill']) for e in ready)
        checks['charged_at_both_starts']=all(type(e['remaining_charge']) in (int,float) and math.isfinite(e['remaining_charge']) and 0<=e['remaining_charge'] and cfg['minimum_charge']<=e['remaining_charge']+cfg['charge_per_start']<=1+1e-12 for e in ready)
        checks['readiness_matches_original_start']=all(e['number']==n+1 and e['seconds']==starts[n]['seconds'] for n,e in enumerate(ready))
        checks['ordered_burns_and_coast']=starts[0]['seconds']<valves[0]['seconds']<stops[0]['seconds']<starts[1]['seconds']<valves[1]['seconds']<stops[1]['seconds']<p['seconds']
        coast=(stops[0]['seconds'],starts[1]['seconds'])
        checks['restart_preparation_in_coast']=all(any(e.get('contact')==contact and e.get('level') is True and coast[0]<e['seconds']<coast[1] for e in prep['events']) for contact in ('lox_pump','fuel_pump','recharge','prevalves_open'))
        checks['both_ullage_modules_before_restart']=all(any(e['kind']=='ullage_on_'+str(n) and coast[0]<e['seconds']<coast[1] for e in events) for n in (1,2))
        ullage=prop['ullage']['engines']
        checks['finite_ullage_impulse_and_reserves']=len(ullage)==2 and all(positive(e['impulse']) and positive(e['burned']) and positive(e['propellant']) for e in ullage)
        checks['attitude_jet_execution']=all(len(e['attitude'])==3 and all(positive(j['impulse']) and j['starts']>0 for j in e['attitude']) for e in ullage)
        aps=p['aps'];checks['coast_attitude_mode']=aps['mode']=='coast_three_axis' and aps['burn_mode_contacts']==[False,False]
        checks['coast_mode_commanded']=all(any(e['contact']==n and e['level'] is False and coast[0]<e['seconds']<coast[1] for e in aps['contact_events']) for n in (0,1))
        vent=prop['continuous_vent'];ve=vent['events']
        opened=[e['seconds'] for e in ve if e['contact']=='override_open_on' and e['open'] and coast[0]<e['seconds']<coast[1]]
        closed=[e['seconds'] for e in ve if e['contact']=='close_on' and not e['open'] and coast[0]<e['seconds']<coast[1]]
        checks['vent_coast_then_close_for_restart']=bool(opened and closed) and min(opened)<max(closed)
        checks['vent_physical_mass_and_impulse']=positive(vent['vented_kg']) and positive(vent['impulse_ns'])
        phases=dict(first_start_s=starts[0]['seconds'],parking_cutoff_s=coast[0],restart_s=coast[1],injection_cutoff_s=stops[1]['seconds'],end_s=p['seconds'],start_readiness=ready)
    except (KeyError,IndexError,TypeError,ValueError,StopIteration) as error:
        checks['complete_phase_evidence']=False;issues.append(str(error))
    return dict(passed=all(checks.values()) and not issues,checks=checks,issues=issues,phases=phases,requirement='SF-3',scope='Integrated phase execution with documented engineering estimates',physical_calibration_verified=False,historical_trajectory_validated=False,cfs_parity_verified=False)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--record',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    raw=a.record.read_bytes();result=assess(json.loads(raw));result['record_sha256']=hashlib.sha256(raw).hexdigest()
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result));raise SystemExit(not result['passed'])
