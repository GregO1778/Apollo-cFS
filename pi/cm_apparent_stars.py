"""Independent apparent-star inputs for a known synthetic circular orbit.

Artemis P51-P53 LOCSAM/CORPLAN, printed pp767/787. The first-order annual
and spacecraft-velocity aberration belongs in the observed sight line; raw
catalog vectors cannot be used as apparent observations. No AGC memory reads.
"""
import math
from reference_frames import vector
from rigid_body import cross

ECLIPTIC_ABERRATION=[0.,-.0000395319722,.0000911652662]
LIGHT_M_S=299792458.


def apparent(star,observer_velocity,sun_direction=(1.,0.,0.)):
    star=vector(star,3,'Catalog star');velocity=vector(observer_velocity,3,'Observer velocity')
    sun=vector(sun_direction,3,'Solar direction')
    if abs(math.hypot(*star)-1)>1e-8 or abs(math.hypot(*sun)-1)>1e-10:raise ValueError('Unit catalog and solar directions required')
    annual=cross(sun,ECLIPTIC_ABERRATION)
    v=[star[i]+annual[i]+velocity[i]/LIGHT_M_S for i in range(3)]
    n=math.hypot(*v)
    return [x/n for x in v]


def circular_velocity(seconds,position0,velocity0,mu):
    if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0:raise ValueError('Nonnegative finite circular epoch required')
    r=math.hypot(*position0);omega=math.sqrt(mu/r**3)
    if abs(sum(a*b for a,b in zip(position0,velocity0)))>1e-6*r or abs(math.hypot(*velocity0)**2-mu/r)>1e-6*mu/r:
        raise ValueError('Circular initial state required')
    return [v*math.cos(omega*seconds)-omega*p*math.sin(omega*seconds) for p,v in zip(position0,velocity0)]
