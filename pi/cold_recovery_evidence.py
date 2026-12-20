"""Cold recovery evidence checks plus independent continuous trajectory audit."""
from types import SimpleNamespace as NS
from ags_physical_recovery_evidence import assess as physical_assess
from cold_navigation_qualification import assess as navigation_assess

def assess(result):
 errors=[]
 try:
  v=result['before_connect'];p=NS(guidance_quarantine=v['guidance_quarantine'],elapsed=v['seconds'])
  errors.extend(physical_assess(result)['failures']);errors.extend(navigation_assess(p,result['proof'])['failures'])
  if result['cold_boot_records']!=result['proof']['cold_navigation']['cores']:errors.append('Independent boot records disagree')
  if result['cold_alignment']!=result['proof']['cold_navigation']['alignment']:errors.append('Independent optical records disagree')
  for row in result['outage']:
   q=row['guidance_quarantine']
   if q.get('core_loss')!=['AGS','LM'] or q.get('navigation_valid') is not False or q.get('automatic_restart_permitted') is not False:errors.append('Erased outage not isolated')
 except (KeyError,TypeError,ValueError,IndexError,AttributeError) as e:errors.append(str(e))
 return dict(passed=not errors,failures=errors,scope='Original software with documented engineering sensor/vehicle models',historical_trajectory_validated=False)
