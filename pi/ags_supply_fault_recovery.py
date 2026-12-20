"""All fifteen declared supply-fault combinations on one retained vehicle."""
from itertools import combinations
from guidance_persistent_supply import KINDS
from ags_physical_recovery import resume
from ags_retained_recovery import RecoverySession
from ags_powered_abort import execute as abort
from ags_outage_recovery_evidence import assess
CASES=tuple(combo for n in range(1,5) for combo in combinations(KINDS,n))

def execute(bridge=None):
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 def recover(*args):
  rows=[]
  for kinds in CASES:
   f=resume(*args,outage_seconds=3.,supply_faults=kinds,guard_gimbals=True);f['independent_audit']=assess(f);rows.append(f)
   if not f['passed'] or not f['independent_audit']['passed']:break
  checks=dict(all_recovered=len(rows)==15 and all(f['passed'] and f['independent_audit']['passed'] for f in rows),continuous=all(b['pre_outage']==a['final'] for a,b in zip(rows,rows[1:])))
  return dict(passed=all(checks.values()),checks=checks,recoveries=rows,hardware_qualification=False,historical_trajectory_validated=False)
 return abort(s,initial,duration=90,recovery=recover)
