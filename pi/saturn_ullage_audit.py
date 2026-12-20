"""Independent piecewise analytic check of recorded original ullage commands.

Uses whole on/off intervals rather than the plant's 20 ms integration. This is
an impulse/consumption check, not historical trajectory or settling validation.
"""
import argparse,json,math
from pathlib import Path


def audit(run):
    config=run['configuration']['propulsion']['ullage'];duration=run['plant']['seconds']
    state=run['plant']['propulsion']['ullage'];results=[]
    for i,(on,off) in enumerate(((0o136,0o176),(0o66,0o46))):
        events=[e for e in run['events'] if e['stage_mask']==0o10000000 and e['address'] in (on,off)]
        if not events or not any(e['address']==on for e in events) or not any(e['address']==off for e in events):raise ValueError('Missing original on/off sequence for ullage engine '+str(i+1))
        c=config[i];t=0.;fraction=0.;command=False;integral=0.;starts=0
        for e in events+[dict(address=off,cycle=None)]:
            now=duration if e['cycle'] is None else e['cycle']*168/2048000
            if now<t or now>duration:raise ValueError('Nonmonotone/out-of-run ullage event')
            dt=now-t;tau=c['rise_s'] if command else c['fall_s'];target=float(command)
            integral+=target*dt+(fraction-target)*tau*(-math.expm1(-dt/tau))
            fraction=target+(fraction-target)*math.exp(-dt/tau)
            if e['cycle'] is not None:
                new=e['address']==on
                if new and not command:starts+=1
                command=new
            t=now
        # This analytic acceptance covers a healthy nondepleted coast firing.
        # An exhausted module is separately tested, never hidden by clipping here.
        used=integral*c['flow_kg_s']
        if used>=c['propellant_kg']:raise ValueError('Coast audit requires an unexhausted module')
        expected=integral*c['thrust_n'];actual=state['engines'][i]
        checks=dict(impulse=math.isclose(actual['impulse'],expected,rel_tol=1e-10,abs_tol=1e-10),
                    consumption=math.isclose(actual['burned'],used,rel_tol=1e-10,abs_tol=1e-12),
                    remaining=math.isclose(actual['propellant'],c['propellant_kg']-used,rel_tol=1e-10,abs_tol=1e-12),
                    starts=actual['starts']==starts,command=actual['command']==command)
        results.append(dict(engine=i+1,checks=checks,expected_impulse_ns=expected,actual_impulse_ns=actual['impulse'],
                            expected_consumption_kg=used,actual_consumption_kg=actual['burned'],events=events))
    return dict(passed=all(all(r['checks'].values()) for r in results),engines=results,full_flight_validated=False,
                scope='Analytic verification of original-selector-driven synthetic ullage response; no settling or flight calibration')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=audit(json.loads(a.run.read_text()));a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r,indent=2));raise SystemExit(not r['passed'])
