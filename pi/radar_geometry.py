"""Ideal radar geometry in one common Cartesian frame; no AGC wire encoding."""
import math
from reference_frames import vector

class OrbitTarget:
    """Unpowered target in a specified spherical field; no docking dynamics."""
    def __init__(self, position, velocity, mu, radius,gravity=None):
        from staging import ReleasedStage
        # The point-mass propagator is mass-independent. Unit mass is internal,
        # not a spacecraft mass estimate and is not exposed as target telemetry.
        self.body=ReleasedStage('radar target',1,position,velocity,0,mu,radius,gravity=gravity)

    def advance_to(self, elapsed):
        import copy
        if type(elapsed) not in (int,float) or not math.isfinite(elapsed) or elapsed<self.body.seconds:
            raise ValueError('Radar target time must be finite and monotonic')
        if elapsed-self.body.seconds>60:
            raise ValueError('Radar target updates must be at most 60 seconds apart')
        candidate=copy.copy(self.body)
        try:
            while elapsed-candidate.seconds>1e-12:
                candidate.step(min(.02,elapsed-candidate.seconds))
                # Radar target contact remains unsupported. A terminal body no
                # longer advances its clock, so reject it before another slice.
                if candidate.impact is not None:
                    raise ValueError('Radar target reached the reference surface')
        except ValueError as exc:
            raise ValueError('Radar target propagation failed: '+str(exc)) from exc
        candidate.seconds=elapsed
        self.body=candidate
        return candidate.position[:],candidate.velocity[:]

    def snapshot(self):
        s=self.body.snapshot()
        return {**({'gravity':s['gravity']} if 'gravity' in s else {}),**{k:s[k] for k in ('seconds','position_m','velocity_m_s','altitude_m',
            'integration_steps','model','impact_dynamics_modeled','flight_calibration_verified')}}

def surface_range(position,beam,radius):
    p=vector(position,3,'Position');b=vector(beam,3,'Beam')
    if type(radius) not in (int,float) or not math.isfinite(radius) or radius<=0:raise ValueError('Positive radius required')
    norm=math.sqrt(sum(x*x for x in b))
    if norm==0 or sum(x*x for x in p)<=radius*radius:raise ValueError('Exterior position and nonzero beam required')
    b=[x/norm for x in b];dot=sum(x*y for x,y in zip(p,b))
    disc=dot*dot-(sum(x*x for x in p)-radius*radius)
    if disc<0:return None
    # Stable near intersection avoids cancellation for a low-altitude beam.
    far=-dot+math.sqrt(disc)
    if far<=0:return None
    near=(sum(x*x for x in p)-radius*radius)/far
    return near if near>=0 else None

def rendezvous(observer_position,observer_velocity,target_position,target_velocity):
    p=vector(observer_position,3,'Observer position');v=vector(observer_velocity,3,'Observer velocity')
    t=vector(target_position,3,'Target position');w=vector(target_velocity,3,'Target velocity')
    delta=[t[i]-p[i] for i in range(3)];distance=math.sqrt(sum(x*x for x in delta))
    if distance==0:raise ValueError('Radar range undefined for coincident objects')
    return {'range_m':distance,'range_rate_m_s':sum(delta[i]*(w[i]-v[i]) for i in range(3))/distance,
            'line_of_sight':[x/distance for x in delta]}
