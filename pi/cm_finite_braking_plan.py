"""Synthetic ground estimate of finite SPS braking and post-burn handoff.

Uses a midpoint impulse with independent J2 coast propagation and a rocket
mass-flow duration estimate. This plans original P30 inputs only: it never
changes the physical vehicle, original flight code, or acceptance thresholds.
"""
import math
from cm_rendezvous_navigation import predict


def plan(position,velocity,epoch,target_at,mass,thrust,exhaust,mu,radius,j2,handoff_s=20.):
    if any(type(x) not in (int,float) or not math.isfinite(x) for x in (epoch,mass,thrust,exhaust,handoff_s)) or min(mass,thrust,exhaust)<=0 or not 0<=handoff_s<=60:
        raise ValueError('Finite positive propulsion and bounded handoff required')
    target=target_at(epoch)
    delta=[a-b for a,b in zip(target['velocity_m_s'],velocity)]
    rows=[]
    for _ in range(12):
        magnitude=math.hypot(*delta)
        duration=mass*exhaust/thrust*(-math.expm1(-magnitude/exhaust))
        if not 0<duration<=90:raise ValueError('Finite braking estimate exceeds 90 second burn envelope')
        first=predict(position,velocity,duration/2,mu,radius,j2)
        final=predict(first['position_m'],[a+b for a,b in zip(first['velocity_m_s'],delta)],duration/2+handoff_s,mu,radius,j2)
        target=target_at(epoch+duration+handoff_s)
        residual=[a-b for a,b in zip(target['velocity_m_s'],final['velocity_m_s'])]
        rows.append(dict(duration_s=duration,residual_m_s=residual[:]))
        if math.hypot(*residual)<.0001:break
        delta=[a+b for a,b in zip(delta,residual)]
    else:raise ValueError('Finite braking plan did not converge')
    return dict(delta_inertial_m_s=delta,duration_s=duration,handoff_s=handoff_s,
                endpoint_seconds=epoch+duration+handoff_s,predicted_endpoint=final,
                target_endpoint=target,iterations=rows,
                assumption='Engineering estimate: rocket-duration midpoint impulse and 20 s nominal crew handoff; perfect synthetic navigation; not historical targeting')
