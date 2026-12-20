"""Carry a connected cFS stack into a vacuum coast without granting CSM handoff."""
import math
from fractions import Fraction
from saturn_injection_validation import assess
from apollo17_transfer import coast


def endpoint(run, config, history, identity):
    final=run['final']
    if not (run['control_and_routing_passed'] and run['passed'] and
            run['steps']==history['barriers'] and history['output_counts_reconciled']):
        raise ValueError('Incomplete cFS sequence')
    clocks=history['computer_seconds']
    if set(clocks)!={'LVDC','CM','LM','AGS'}:
        raise ValueError('Missing computer clock')
    for clock in clocks.values():
        if abs(Fraction(**clock)-final['seconds'])>1e-5:
            raise ValueError('Epoch discontinuity')
    if final['cm_control']['source']!='LVDC' or not final['propulsion']['stages']['SIVB']['attached']:
        raise ValueError('Unexpected stack ownership')
    mass=final['mass_properties']['mass']
    if not math.isfinite(mass) or mass<=0:
        raise ValueError('Invalid stack mass')
    for key in ('controller/saturn_flight.py','controller/saturn_propulsion.py','runtime/core-cpu1'):
        if len(bytes.fromhex(identity[key]))!=32:
            raise ValueError('Missing runtime identity')
    record=dict(plant=final, configuration=config, passed=run['passed'],model_source_sha256=identity)
    checks=assess(record)['checks']
    # Navigation state is not present in this recording. Never report it as verified.
    checks.pop('healthy_navigation')
    if not all(checks.values()):
        raise ValueError('Failed discrete injection checks '+str(checks))
    return record,checks


def project(record,ephemeris,dt):
    arc=coast(record,ephemeris,dt,stop_at_surface=True)
    p=record['plant']
    if arc['start']['state']!=p['position_m']+p['velocity_m_s'] or arc['retained_stack_mass_properties']!=p['mass_properties']:
        raise ValueError('State substitution')
    return arc

def approach(record, ephemeris, arc, dt, correction, direction):
    """Hypothetical impulse at 24 h. Stop at first surface or closest approach."""
    from apollo17_transfer import step, origin_state, EphemerisGravity
    c=record['configuration']
    if not 0<dt<=120 or not math.isfinite(correction) or abs(math.hypot(*direction)-1)>1e-10:
        raise ValueError('Invalid trial')
    field=EphemerisGravity(c['mu_m3_s2'],c['radius_m'],c['gravity'],ephemeris)
    moon=ephemeris['bodies'][0]
    t=86400.
    first,=[x for x in arc['hourly'] if x['range_s']==t]
    y=first['state'].copy()
    for i in range(3):
        y[i+3]+=correction*direction[i]
    def metrics(epoch,state):
        p,v,_=origin_state(moon,epoch)
        r=[x-u for x,u in zip(state[:3],p)]
        w=[x-u for x,u in zip(state[3:],v)]
        radius=math.hypot(*r)
        return radius-1737400, sum(x*u for x,u in zip(r,w))/radius, math.hypot(*w)
    if metrics(t,y)[1]>=0:
        raise ValueError('Not inbound')
    while t<120*3600:
        candidate=step(field,t,y,dt)
        h,speed,_=metrics(t+dt,candidate)
        if h<=0 or speed>=0:
            lo,hi=0.,dt
            for _ in range(40):
                mid=(lo+hi)/2
                alt,radial,_=metrics(t+mid,step(field,t,y,mid))
                if alt<=0 or radial>=0:
                    hi=mid
                else:
                    lo=mid
            final=step(field,t,y,hi)
            alt,radial,v=metrics(t+hi,final)
            return dict(seconds=t+hi,state=final,altitude_m=alt,radial_m_s=radial,
                        speed_m_s=v,intersection=alt<.001,impulse_m_s=correction)
        t+=dt
        y=candidate
    raise ValueError('No approach within 120 h')


def trial_direction(arc,ephemeris):
    from apollo17_transfer import origin_state
    s=arc['hourly'][-1]
    p,v,_=origin_state(ephemeris['bodies'][0],s['range_s'])
    r=[x-y for x,y in zip(s['state'][:3],p)]
    w=[x-y for x,y in zip(s['state'][3:],v)]
    k=sum(x*y for x,y in zip(r,w))/sum(x*x for x in w)
    b=[x-k*y for x,y in zip(r,w)]
    return [x/math.hypot(*b) for x in b]
