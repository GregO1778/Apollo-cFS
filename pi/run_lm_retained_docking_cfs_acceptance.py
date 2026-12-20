"""Replay actual P12-to-docking continuation on cFS and audit preserved native evidence."""
import json,hashlib
from pathlib import Path
from run_lm_reference_clock_cfs_acceptance import run as isolated
from run_lm_retained_handoff_cfs_acceptance import flight
from lm_retained_docking_evidence import assess,compare

def main(runtime,build,output,reference):
 out=Path(output);out.mkdir(exist_ok=False);reference=Path(reference);raw=reference.read_bytes();native=json.loads(raw);audit=assess(native)
 if not audit['passed']:raise ValueError('Native retained-docking reference failed independent audit: '+str(audit['failures']))
 (out/'reference.json').write_text(json.dumps(dict(path=str(reference),sha256=hashlib.sha256(raw).hexdigest(),audit=audit),indent=2)+'\n')
 def execute(c):
  return flight(c.bridge,lambda *row:print('cFS',json.dumps(row),flush=True) if len(row)==1 else print('cFS ascent',row[1],flush=True) if row and row[0]=='ASCENT' and row[1]%100==0 else None,docking=True)
 actual=isolated(runtime,out/'cfs',initializer=execute,result_name='docking',build=build,prepare=False)
 checks={'cfs_run':actual['passed']};audit_cfs=None
 if actual['passed']:
  current=actual['docking']['flight'];checks.update(compare(native,current));audit_cfs=assess(current);checks['cfs_independent_audit']=audit_cfs['passed']
 report=dict(passed=all(checks.values()),checks=checks,native_audit=audit,cfs_audit=audit_cfs,error=actual.get('error'),historical_trajectory_validated=False)
 (out/'summary.json').write_text(json.dumps(report,indent=2)+'\n');return report
