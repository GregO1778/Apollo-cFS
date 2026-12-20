"""Repeated retained-state outages on the same original computers and vehicle."""
from ags_physical_recovery import resume
from ags_retained_recovery import RecoverySession
from ags_powered_abort import execute as abort
from guidance_outage_clock import plan
from ags_outage_recovery_evidence import assess
CASES={'short-repeat':(.02,.02),'mixed-repeat':(3.,7.98),'upper-repeat':(20.,39.98)}
def execute(bridge=None,*,outages=(3.,7.98)):
 durations=tuple(plan(x)['seconds'] for x in outages)
 if len(durations)<2:raise ValueError('At least two outages required')
 plan(round(sum(durations)*50)/50)
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 def recover(*args):
  rows=[]
  for duration in durations:
   f=resume(*args,outage_seconds=duration);f['independent_audit']=assess(f);rows.append(f)
   if not f['passed'] or not f['independent_audit']['passed']:break
  checks=dict(all_recovered=len(rows)==len(durations) and all(f['passed'] and f['independent_audit']['passed'] for f in rows),continuous=all(b['pre_outage']==a['final'] for a,b in zip(rows,rows[1:])))
  return dict(passed=all(checks.values()),checks=checks,recoveries=rows,outages=durations,historical_trajectory_validated=False,hardware_qualification=False)
 return abort(s,initial,duration=90,recovery=recover)
