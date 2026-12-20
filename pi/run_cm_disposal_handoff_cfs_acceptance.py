"""Continuous original P62 request, CM/SM release, autonomous disposal and P63 hold."""
import argparse,json,hashlib
from pathlib import Path
from cm_entry_attitude_acceptance import run
from sm_disposal import estimate
from c1_cfs_powered import CfsLmComputer
from run_lm_reference_clock_cfs_acceptance import run as isolated

def acceptance(computer,earth_landing=False):
    options=dict(entry_flight=earth_landing,earth_landing=earth_landing,pressure_landing=earth_landing)
    native=run(progress=lambda r:print('native',json.dumps(r),flush=True),disposal_configuration=estimate(),**options)
    if not native['passed']:return dict(passed=False,native=native)
    actual=run(CfsLmComputer(computer.bridge,target='CM'),progress=lambda r:print('cFS',json.dumps(r),flush=True),disposal_configuration=estimate(),**options)
    keys=('checks','samples','plant','output_frames','output_sha256','hold_maximum','control_envelope','separation','released_SM')
    if earth_landing:keys=('checks','samples','plant','output_frames','output_sha256','separation','ephemeris','navigation_error_maximum','programs')
    comparisons={k:k in native and native[k]==actual.get(k) for k in keys}
    checks={}
    for name,r in (('native',native),('cfs',actual)):
        d=r.get('separation',{}).get('disposal')
        checks[name+'_independent_disposal']=bool(d and d['burned_kg']>0 and all(j['level']==0 for j in d['rcs']['jets']))
        phase='original_entry_transition' if earth_landing else 'original_P63'
        checks[name+'_'+phase]=r.get('checks',{}).get(phase,False)
        if earth_landing:checks[name+'_terminal_water_contact']=r.get('checks',{}).get('terminal_water_contact',False)
        checks[name+'_continuous_no_fault']=r.get('checks',{}).get('healthy',False)
    return dict(passed=native['passed'] and actual['passed'] and all(comparisons.values()) and all(checks.values()),
                checks=checks,comparisons=comparisons,native=native,cfs=actual,historical_flight_validated=False)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for key in ('runtime','build','output'):p.add_argument('--'+key,required=True)
    p.add_argument('--earth-landing',action='store_true')
    a=p.parse_args();r=isolated(a.runtime,a.output,lambda c:acceptance(c,a.earth_landing),'disposal_handoff',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'))));raise SystemExit(not r['passed'])

