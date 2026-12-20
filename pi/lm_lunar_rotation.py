"""Luminary210 mean lunar frame for matching a controlled software benchmark.

Equations/constants: PLANETARY_INERTIAL_ORIENTATION.agc pp.1141–1143,
CONTROLLED_CONSTANTS.agc pp.46/55. This is the onboard mean-frame model;
it is not an independent modern lunar ephemeris or a flight-calibration claim.
"""
import math
from reference_frames import vector


def mean_frame(clock_seconds, tephem_centiseconds):
    if type(clock_seconds) not in (int,float) or not math.isfinite(clock_seconds) or type(tephem_centiseconds) is not int or not 0<=tephem_centiseconds<2**42:
        raise ValueError('Finite mission clock and explicit unsigned TEPHEM required')
    t=clock_seconds*100+tephem_centiseconds
    b=2*math.pi*(.06511941688-1.145529390e-16*t)
    n=2*math.pi*(.8788308600-1.703706128e-11*t)
    f=2*math.pi*(.6552737750+4.253263471e-9*t)
    # Normalize the published rounded sine/cosine pair, a <1e-10 correction.
    si=.02676579050;ci=.9996417320;length=math.hypot(si,ci);si/=length;ci/=length
    a=[math.cos(n),math.cos(b)*math.sin(n),math.sin(b)*math.sin(n)]
    bv=[-math.sin(n),math.cos(b)*math.cos(n),math.sin(b)*math.cos(n)]
    cv=[0.,-math.sin(b),math.cos(b)]
    d=[ci*x-si*y for x,y in zip(bv,cv)]
    pole=[si*x+ci*y for x,y in zip(bv,cv)]
    rows=[[-math.cos(f)*x-math.sin(f)*y for x,y in zip(a,d)],
          [math.sin(f)*x-math.cos(f)*y for x,y in zip(a,d)],pole]
    return dict(inertial_to_fixed=rows,angular_velocity_inertial_rad_s=[2.6616994890062991e-6*x for x in pole])


def fixed_to_inertial(position,clock_seconds,tephem_centiseconds,libration_rad):
    p=vector(position,3,'Moon-fixed position');l=vector(libration_rad,3,'Explicit lunar libration vector')
    from rigid_body import cross
    shifted=[a+b for a,b in zip(p,cross(l,p))]
    m=mean_frame(clock_seconds,tephem_centiseconds)['inertial_to_fixed']
    return [sum(m[j][i]*shifted[j] for j in range(3)) for i in range(3)]
