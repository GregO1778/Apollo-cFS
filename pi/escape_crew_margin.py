"""Explain strict crew-abort margin without changing its acceptance criteria.

Correct inhibition and successful recovery are separate results. This report
must never turn a correctly inhibited, impacted escape into a passing mission.
"""
import copy,math
from escape_turnaround_evidence import assess as turnaround
from escape_recovery_evidence import assess as recovery

def diagnose(plant):
 result=dict(passed=False,evidence_valid=False,status='invalid_evidence',failures=[],historical_qualification=False)
 try:
  e=plant['escape'];j=e['tower_jettison'];q=j['simulated_crew_qualification'];c=q['configuration']
  for key in ('maximum_angle_deg','maximum_rate_rad_s','hold_s','minimum_airspeed_m_s'):
   if type(c[key]) not in (int,float) or not math.isfinite(c[key]) or c[key]<=0:raise ValueError('Invalid crew limit: '+key)
  if any(c[k]!=v for k,v in {'maximum_angle_deg':5.,'maximum_rate_rad_s':.05,'hold_s':10.,'minimum_airspeed_m_s':1.}.items()):raise ValueError('Strict crew acceptance policy changed')
  if type(j['released']) is not bool:raise ValueError('Invalid release state')
  policy=e['configuration']['tower_jettison']['simulated_crew_qualification']
  if policy!=c:raise ValueError('Crew policy differs from configuration')
  audit=turnaround(plant,expect_release=j['released'],expect_qualification=q['qualified_at'] is not None)
  if not audit['passed']:
   result['failures']=audit['failures'];return result
  rows=q['observations'];best=0.;window=None;violations={k:0 for k in ('motor_not_burned_out','canard_not_deployed','airspeed_too_low','angle_above_limit','rate_above_limit','sample_gap')}
  previous=None
  for row in rows:
   t=row['seconds']
   for key,bad in [('motor_not_burned_out',not row['burnout']),('canard_not_deployed',not row['canard_deployed']),('airspeed_too_low',row['airspeed_m_s']<c['minimum_airspeed_m_s']),('angle_above_limit',row['angle_deg'] is None or row['angle_deg']>c['maximum_angle_deg']),('rate_above_limit',row['rate_rad_s']>c['maximum_rate_rad_s']),('sample_gap',previous is not None and t-previous>.020000001)]:
    violations[key]+=int(bad)
   if row['stable_since_s'] is not None:
    duration=t-row['stable_since_s']
    if window is None or duration>best:best=duration;window=dict(start_s=row['stable_since_s'],last_observation_s=t)
   previous=t
  checks=dict(turnaround=turnaround(plant),recovery=recovery(plant,require_contact=True,require_nominal_recovery=True))
  terminal=any(b.get('terminal') is True for b in plant['released_bodies'] if b['name'] in ('CM_ESCAPE','CM_ABORT'))
  passed=all(x['passed'] for x in checks.values())
  result.update(passed=passed,evidence_valid=True,status='passed' if passed else 'failed_terminal' if terminal else 'in_progress',policy=copy.deepcopy(c),release_s=e['release_seconds'],qualified_s=q['qualified_at'],longest_verified_hold_s=best,hold_shortfall_s=max(0.,c['hold_s']-best),longest_window=window,observation_count=len(rows),violations=violations,checks=checks,failures=[failure for check in checks.values() for failure in check['failures']])
 except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError) as exc:
  result['failures'].append('Incomplete or invalid crew evidence: '+str(exc))
 return result


def main(argv=None):
 import argparse,json
 from pathlib import Path
 parser=argparse.ArgumentParser(description='Audit the unchanged strict crew gate and explain recovery shortfall.')
 parser.add_argument('evidence',type=Path,help='Original flight JSON or plant snapshot')
 parser.add_argument('--output',type=Path,required=True)
 args=parser.parse_args(argv)
 try:
  saved=json.loads(args.evidence.read_text(encoding='utf-8'));report=diagnose(saved.get('plant',saved))
 except (OSError,ValueError,AttributeError) as exc:report=dict(passed=False,evidence_valid=False,status='invalid_evidence',failures=[str(exc)])
 args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf-8')
 print(report['status'])
 return 0 if report['passed'] else 1 if report['evidence_valid'] else 2

if __name__=='__main__':raise SystemExit(main())
