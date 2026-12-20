"""Audit unchanged P12 targets and native/cFS maintained-command flight evidence."""
import argparse,json,math
from pathlib import Path


def assess(directory):
    directory=Path(directory)
    native=json.loads((directory/'native.json').read_text())
    cfs=json.loads((directory/'cfs/powered-flight.json').read_text())
    from lm_powered_acceptance import assess_ascent
    checks=dict(native_targets=assess_ascent(native)['passed'],cfs_targets=assess_ascent(cfs)['passed'])
    diagnostics=cfs.get('bridge_diagnostics',{})
    checks['acknowledged_commands']=bool(diagnostics.get('commands_sent')) and diagnostics.get('commands_sent')==diagnostics.get('commands_confirmed') and not diagnostics.get('recent_failures')
    for name,result in [('native',native),('cfs',cfs)]:
        checks[name+'_maintained_model']='maintained_on' in result['vehicle']['ascent_engine']
    a=native['trace'];b=cfs['trace']
    checks['trace_length']=len(a)==len(b) and len(a)>0
    differences={}
    if checks['trace_length']:
        for key in ('position','velocity','nav_position','nav_velocity'):
            if any(not isinstance(row.get(key),list) or len(row[key])!=3 for row in a+b):
                checks[key+'_agreement']=False
                continue
            differences[key]=max(abs(x-y) for left,right in zip(a,b) for x,y in zip(left[key],right[key]))
            checks[key+'_agreement']=math.isfinite(differences[key]) and differences[key]<=1e-6
        for key in ('seconds','fuel_kg','engine_force_n'):
            differences[key]=max(abs(left[key]-right[key]) for left,right in zip(a,b))
            checks[key+'_agreement']=math.isfinite(differences[key]) and differences[key]<=1e-6
        checks['dsky_agreement']=all(left['dsky']==right['dsky'] for left,right in zip(a,b))
    return dict(passed=all(checks.values()),checks=checks,maximum_differences=differences,
                native_targets=assess_ascent(native),cfs_targets=assess_ascent(cfs),
                commands_confirmed=diagnostics.get('commands_confirmed'),package2_complete=False,
                scope='Original P12 nominal maintained-ON ascent, not integrated CES abort/staging or historical flight qualification')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args()
    r=assess(a.directory);(a.directory/'comparison.json').write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps(r,indent=2));raise SystemExit(0 if r['passed'] else 1)
