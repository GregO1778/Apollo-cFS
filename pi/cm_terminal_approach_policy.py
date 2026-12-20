"""Estimated crew translation targets for an inertially fixed +X docking port.

Perfect relative navigation; no direct thruster or vehicle-state commands.
The insertion hold keeps the CM behind the drogue until lateral motion settles.
"""
import math
from reference_frames import vector


def desired_velocity(position,velocity,target_position,target_velocity,aligned=False):
    r=[a-b for a,b in zip(vector(position,3,'CM position'),vector(target_position,3,'Target position'))]
    relative=[a-b for a,b in zip(vector(velocity,3,'CM velocity'),vector(target_velocity,3,'Target velocity'))]
    gap=-r[0]-5.3;lateral=math.hypot(*r[1:]);transverse=math.hypot(*relative[1:])
    # Acquire the corridor at a stand-off, including recovery from an overshot
    # waypoint. Never request forward terminal motion from behind the drogue.
    acquired=aligned or (10.<gap<40. and lateral<.1 and transverse<.02)
    goal=-5.3 if acquired else -25.3
    error=goal-r[0]
    axial=math.copysign(min(5.,math.sqrt(.04*abs(error))),error) if error else 0.
    if acquired:axial=.12 if gap>0 else 0.
    elif abs(error)<30:axial=max(-.2,min(.2,error/5.))
    lateral_velocity=[max(-1.,min(1.,-x/5.)) for x in r[1:]]
    return dict(velocity_m_s=[target_velocity[0]+axial,*[target_velocity[i]+lateral_velocity[i-1] for i in (1,2)]],
                corridor_acquired=acquired,axial_gap_m=gap,lateral_gap_m=lateral,
                deadband_m_s=.005 if math.hypot(*r)<40 else .03,step_s=.02 if math.hypot(*r)<100 else .2)


def oriented_velocity(position,velocity,target_position,target_velocity,attitude,aligned=False,*,target_rate_body_rad_s=None):
    """Apply the same corridor policy in the current physical target port frame."""
    from reference_frames import quaternion,inverse,rotate
    q=quaternion(attitude);qi=inverse(q)
    relative_position=[a-b for a,b in zip(vector(position,3,'CM position'),vector(target_position,3,'Target position'))]
    relative_velocity=[a-b for a,b in zip(vector(velocity,3,'CM velocity'),vector(target_velocity,3,'Target velocity'))]
    from rigid_body import cross
    rate=vector([0.,0.,0.] if target_rate_body_rad_s is None else target_rate_body_rad_s,3,'Target angular velocity')
    local_position=rotate(qi,relative_position);carried=cross(rate,local_position)
    local_velocity=[v-w for v,w in zip(rotate(qi,relative_velocity),carried)]
    result=desired_velocity(local_position,local_velocity,[0.,0.,0.],[0.,0.,0.],aligned)
    delta=rotate(q,[v+w for v,w in zip(result['velocity_m_s'],carried)])
    result['velocity_m_s']=[a+b for a,b in zip(target_velocity,delta)]
    result['port_to_inertial']=q
    result['target_rate_body_rad_s']=rate
    result['port_carried_velocity_body_m_s']=carried
    return result
