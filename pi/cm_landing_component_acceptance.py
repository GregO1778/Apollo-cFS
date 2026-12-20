"""Physical ELS descent component; not a continued original AGC execution."""
import argparse
import json
import math
from pathlib import Path
from cm_entry_configuration import configuration as cm_config
from cm_entry_environment import estimated_configuration
from cm_earth_landing import configuration, verify_source
from csm_rcs_vehicle import CsmRcsVehicle


def run(dt=.02, available_mains=3):
    c=cm_config();c.pop('navigation');c['entry_environment']=estimated_configuration()
    c['earth_landing']=configuration();c['earth_landing']['available_mains']=available_mains
    # Independent nominal lower-atmosphere fixture: body X toward zenith.
    c['position_m']=[c['radius_m']+8000,0,0]
    c['velocity_m_s']=[-150.,c['position_m'][0]*7.2921151467e-5,0]
    c['body_to_inertial']=[1.,0.,0.,0.];c['body_rate_rad_s']=[0.,0.,0.]
    p=CsmRcsVehicle(c);source=verify_source()
    while p.earth_landing.impact is None and p.seconds<1000:p.step(dt)
    impact=p.earth_landing.impact
    events=[e['name'] for e in p.earth_landing.events]
    checks=dict(contact=impact is not None,full_open='main_full_open' in events,
                source_sequence=events==['apex_cover_release','drogue_line_stretch','drogue_disreef',
                    'drogue_disconnect_pilot_deploy','main_line_stretch','main_second_reef','main_full_open','water_contact_terminal'],
                retained_and_released_mass=abs(p.dry+p.rcs.fuel+p.earth_landing.released_mass-5500)<1e-8,
                healthy=p.fault is None,
                # Engineering fixture bound declared before this run, not historical.
                nominal_descent_speed=impact is not None and 0<impact['downward_speed_m_s']<(10. if available_mains==3 else 13.),
                finite_state=all(math.isfinite(x) for x in p.position+p.velocity+p.body.rate))
    return dict(passed=all(checks.values()),checks=checks,plant=p.snapshot(),source=source,
                step_s=dt,original_engine_execution=False,historical_flight_validated=False)


if __name__=='__main__':
    a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);a.add_argument('--step',type=float,default=.02)
    a.add_argument('--mains',type=int,default=3);args=a.parse_args()
    d=run(args.step,args.mains);args.output.write_text(json.dumps(d,indent=2)+'\n')
    print(json.dumps(dict(passed=d['passed'],checks=d['checks'],impact=d['plant']['earth_landing']['impact'])))
    raise SystemExit(not d['passed'])
