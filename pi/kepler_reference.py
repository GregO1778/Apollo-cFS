"""Independent elliptic two-body reference, never used to force the vehicle.

Solves Kepler's equation in eccentric anomaly from an arbitrary bound state.
No physical-plant integration, AGC outputs, or fitted trajectory samples used.
Not a historical reference and not suitable for perturbed multi-body flight.
"""
import math


def propagate(position, velocity, seconds, mu):
    if (len(position) != 3 or len(velocity) != 3 or
        any(type(x) not in (float, int) or not math.isfinite(x)
            for x in [*position, *velocity, seconds, mu]) or mu <= 0):
        raise ValueError('Finite three-vectors, time and positive mu required')
    r0 = math.hypot(*position)
    if r0 == 0:
        raise ValueError('Nonzero initial radius required')
    v2 = sum(x*x for x in velocity)
    alpha = 2/r0-v2/mu
    if alpha <= 0:
        raise ValueError('Bound elliptic orbit required')
    h = [position[1]*velocity[2]-position[2]*velocity[1],
         position[2]*velocity[0]-position[0]*velocity[2],
         position[0]*velocity[1]-position[1]*velocity[0]]
    if math.hypot(*h) <= 1e-12*math.sqrt(mu*r0):
        raise ValueError('Radial collision orbit unsupported')
    a = 1/alpha
    n = math.sqrt(mu/a**3)
    ecos = 1-r0/a
    esin = sum(x*y for x,y in zip(position, velocity))/math.sqrt(mu*a)
    # delta-E equation: dE - ecos*sin(dE) + esin*(1-cos(dE)) = n*dt.
    # Reduce whole periods first to avoid loss of trigonometric precision.
    mean = math.remainder(n*seconds, 2*math.pi)
    lo, hi = mean-2., mean+2.
    delta = mean
    for _ in range(100):
        residual = delta-ecos*math.sin(delta)+esin*(1-math.cos(delta))-mean
        if abs(residual) < 2e-14:
            break
        if residual > 0: hi = delta
        else: lo = delta
        slope = 1-ecos*math.cos(delta)+esin*math.sin(delta)
        trial = delta-residual/slope
        delta = trial if lo < trial < hi else (lo+hi)/2
    else:
        raise ValueError('Kepler reference failed to converge')
    f = 1-a/r0*(1-math.cos(delta))
    # Equivalent to dt-(dE-sin(dE))/n without whole-period cancellation.
    g = (esin*(1-math.cos(delta))+(1-ecos)*math.sin(delta))/n
    r = [f*x+g*y for x,y in zip(position, velocity)]
    radius = math.hypot(*r)
    fdot = -math.sqrt(mu*a)*math.sin(delta)/(radius*r0)
    gdot = 1-a/radius*(1-math.cos(delta))
    v = [fdot*x+gdot*y for x,y in zip(position, velocity)]
    return dict(position_m=r, velocity_m_s=v)
