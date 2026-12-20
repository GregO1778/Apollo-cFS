"""Compare scheduled native separation with the saved Linux cFS bench evidence."""
import json
import math
from pathlib import Path
from original_fleet import OriginalFleet


def run():
    root=Path(__file__).resolve().parent
    reference=json.loads((root/'validation/cfs-released-stage.json').read_text())
    if not reference['completed'] or not reference['all_computers_paused']:
        raise ValueError('A completed paused cFS reference is required')
    fleet=OriginalFleet()
    try:
        fleet.command({'command':'load'})
        fleet.command({'command':'connect_vehicle','configuration':json.loads((root/'scenarios/stage-acquisition-bench.json').read_text())})
        fleet.command({'command':'schedule_stage','at':.5})
        actual=fleet.command({'command':'step','seconds':1})
        checks=[]
        for body in (None,'released_body'):
            a=actual['vehicle'] if body is None else actual['vehicle'][body]
            b=reference['vehicle'] if body is None else reference['vehicle'][body]
            for field in ('position_m','velocity_m_s'):
                checks.append(dict(body=body or 'retained',field=field,actual=a[field],expected=b[field],
                    passed=all(math.isclose(x,y,rel_tol=0,abs_tol=1e-8) for x,y in zip(a[field],b[field]))))
        for field in ('pipa_pulses','asa_pulses','attached_mass_kg'):
            a=actual['vehicle'][field];b=reference['vehicle'][field]
            checks.append(dict(field=field,actual=a,expected=b,passed=a==b))
        checks.append(dict(field='LM channel33',passed=actual['computers']['Luminary210']['channel33']==reference['computers']['LM']['state']['channel33']))
        return dict(passed=actual['fault'] is None and all(c['passed'] for c in checks),checks=checks,
                    reference='validation/cfs-released-stage.json',comparison='saved cFS run, not a new cFS execution',
                    full_mission_validated=False,native_state=actual)
    finally:fleet.close()


if __name__=='__main__':
    result=run();path=Path(__file__).resolve().parent/'validation/native-stage-parity.json'
    path.write_text(json.dumps(result,indent=2)+'\n')
    print('PASS' if result['passed'] else 'FAIL')
    raise SystemExit(0 if result['passed'] else 1)
