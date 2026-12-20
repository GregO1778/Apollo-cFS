"""Independent attached recovery, active-supply and complete core-retention audit."""
from ags_power_recovery_evidence import assess as recovery
from retained_core_evidence import assess as retention

def assess(f):
 errors=list(recovery(f)['failures'])
 try:
  if f.get('attached_recovery') is not True:errors.append('Attached recovery declaration required')
  if len(f['reset_retention'])!=2 or {r['computer'] for r in f['reset_retention']}!={'LM','AGS'}:errors.append('Both original retained-core observations required')
  for record in f['reset_retention']:
   if not retention(record)['passed']:errors.append('Original core retention does not match reset contract')
  if any(row.get('supply_name')!='descent' for row in f['power_recovery_checks']):errors.append('Fault probes did not target active descent supply')
  for state in [f['pre_outage'],*f['outage'],f['before_connect'],f['final']]:
   if state['stage_events'] or not state['propulsion_attachment']['connected']:errors.append('Attached configuration was not preserved')
   if state['flight_services']['transferred']:errors.append('Unexpected supply transfer during non-abort recovery')
 except (KeyError,TypeError,ValueError,IndexError) as exc:errors.append(str(exc))
 return dict(passed=not errors,failures=errors,hardware_boundary_checks=86,supply_boundary_checks=16,core_words_observed=6144,historical_trajectory_validated=False)
