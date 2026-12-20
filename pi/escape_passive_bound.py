"""Conditional necessary inequality for the Figure 5 passive model.

This does not integrate or change the simulated controller. The air path here
is the piecewise-linear interpolant of recorded velocity vectors. No claim of
continuous measurement, off-path validity, or bounded aerodynamic uncertainty.
"""
from escape_deployed_vehicle import lookup
from escape_hold_certificate import check
from rigid_body import cross
import math,bisect
from itertools import pairwise
from pathlib import Path

def bound(e,cert,rho,*,center_inertia=False):
    m=e['mass_properties']['current']
    inertia=m['inertia_kg_m2']
    c=e['configuration']['whole_vehicle_deployed']
    d=c['diameter_m']
    s=c['area_m2']
    r=[(x-y)/d for x,y in zip(c['reference_arm_body_m'],m['center_body_m'])]
    rate=cert['rate']
    duration=cert['duration']
    cone=cert['cone']
    rows=e['tower_jettison']['simulated_crew_qualification']['observations']
    pts=[(x['seconds'],x['air_velocity_m_s']) for x in rows if x['canard_deployed']]
    if not check(pts,cert) or not all(x['burnout'] for x in rows if x['canard_deployed']):
        raise ValueError('Expected a certified post-burnout path')
    # Interpolation in roll is convex for the pitch component. The extremum
    # at either signed incidence lies at a table knot or cone boundary.
    def knots(table):
        return sorted({180-cone,180+cone,180}|{x[0] for x in table if 180-cone<x[0]<180+cone})
    def static(table,a):
        cn,ca,cm=lookup(table,a)
        return cm-r[2]*ca+r[0]*cn
    tables=[c[k] for k in ('rows','low_mach_rows') if k in c]
    worst=max(static(table,a) for table in tables for a in knots(table))
    if 'rolled_static' in c:
        # On each angular interval in the cone the pitch coefficient
        # is affine in incidence for fixed roll. At fixed incidence it
        # is A+B*cos(phi) plus a piecewise-linear roll residual.
        from escape_deployed_vehicle import DeployedVehicle
        model=DeployedVehicle(c)
        residual=[0.]
        a=math.radians(175)
        for k in (30,60):
            phi=math.radians(k)
            v=[math.cos(a),math.sin(a)*math.sin(phi),math.sin(a)*math.cos(phi)]
            f,moment,_=model.axial_extension(v,.5)
            values=lookup(c['rolled_static'][str(k)],175)
            residual.append(values[4]-moment[1]+r[2]*(values[0]-f[0])-r[0]*(values[2]-f[2]))
        residual.extend([0.,0.])
        extrema=[]
        angles=list(map(math.radians,[0,30,60,90,180]))
        for table in tables:
            for a in {180-abs(x-180) for x in knots(table)}:
                left,right=static(table,a),static(table,360-a)
                B=(left-right)/2
                for j,(lo,hi) in enumerate(pairwise(angles)):
                    taper=(180-a)/5
                    slope=taper*(residual[j+1]-residual[j])/(hi-lo)
                    points=[lo,hi]
                    if B and abs(slope/B)<=1:
                        z=math.asin(slope/B)
                        points.extend(x for x in (z,math.pi-z) if lo<x<hi)
                    extrema.extend((left+right)/2+B*math.cos(x)+taper*residual[j]+slope*(x-lo) for x in points)
        worst=max(extrema)+1e-12
    derivative=max(abs(lookup(c['rate_rows'],x)[0]) for x in knots(c['rate_rows']))
    # Euler: dH_y/dt = torque_y - (omega x H)_y. Inertia symmetric.
    gyro=rate**2*max(sum(map(abs,row)) for row in inertia)
    if center_inertia:
        # omega cross (I - lambda Id) omega == omega cross I omega.
        # Gershgorin intervals enclose the spectrum of symmetric inertia.
        lo,hi=inertia_interval(inertia)
        gyro=rate**2*(hi-lo)/2
    capacity=2*rate*math.hypot(*inertia[1])
    if rate!=.05 or duration!=10 or cone!=5 or not c.get('continuous_rate_extension'):
        raise ValueError('Requires the strict gate and continuous derivative model')
    start=cert['deadline']-duration
    grid=[]
    for (a,u),(b,v) in pairwise(pts):
        if b<=start:continue
        dt=b-a
        change=[y-x for x,y in zip(u,v)]
        denom=math.hypot(*change)**2
        frac=min(1,max(0,-sum(x*y for x,y in zip(u,change))/denom)) if denom else 0
        speed=math.hypot(*(x+frac*y for x,y in zip(u,change)))
        wind_rate=math.hypot(*cross(u,v))/(dt*speed**2)
        upper=worst+d*derivative*(rate+c['incidence_fraction']*wind_rate)/(2*speed)
        if upper>=0:raise ArithmeticError((a,upper,speed,wind_rate))
        grid.append((max(start,a),b,-.5*rho*s*speed**2*d*upper-gyro))
    # Lower bound on directed pitch impulse over any ten seconds. The exact
    # integral of this piecewise constant lower bound is piecewise linear in
    # window start, so include every knot on either side of the window.
    times=[a for a,b,t in grid]+[grid[-1][1]]
    cumulative=[0.]
    for a,b,t in grid:cumulative.append(cumulative[-1]+(b-a)*t)
    def integral(z):
        k=bisect.bisect_right(times,z)-1
        return cumulative[k]+((z-times[k])*grid[k][2] if k<len(grid) else 0.)
    impulse,t=min((integral(t+duration)-integral(t),t) for x in times for t in (x,x-duration) if start<=t<=times[-1]-duration)
    return dict(min_density_kg_m3=rho,static_coefficient_upper=worst,derivative_magnitude_upper=derivative,
                gyro_bound_nm=gyro,capacity_nms=capacity,min_impulse_bound_nms=impulse,
                window_start_s=t,exclusion_end_s=times[-1],intervals=len(grid),
                impossible_on_interpolant=impulse>capacity)


def inertia_interval(inertia):
    if len(inertia)!=3 or any(len(r)!=3 for r in inertia):
        raise ValueError('Require a 3x3 inertia tensor')
    if any(not math.isfinite(a) or a!=inertia[j][i] for i,row in enumerate(inertia) for j,a in enumerate(row)):
        raise ValueError('Require finite symmetric inertia')
    radii=[sum(abs(a) for j,a in enumerate(row) if j!=i) for i,row in enumerate(inertia)]
    return (min(inertia[i][i]-r for i,r in enumerate(radii)),max(inertia[i][i]+r for i,r in enumerate(radii)))


def terminal_bound(flight,cert):
    """Conditional on the saved linear wind path, with <=1 m terminal height.

    A rigidly rotating atmosphere about the ellipsoid axis cannot change
    normal height. Integrating airspeed backwards bounds height from above.
    No extrapolation beyond this air path or the terminal height assumption.
    """
    plant=flight['plant']
    e=plant['escape']
    cfg=flight['configuration']
    air=cfg['atmosphere']
    profile=air['profile']
    if e['configuration']['whole_vehicle_deployed'].get('dynamic_pivot'):
        raise ValueError('Pivot flow differs from measured wind path')
    if any(any(x['wind_inertial_m_s']) for x in profile) or math.hypot(*cross(
            air['angular_velocity_inertial_rad_s'],cfg['surface']['axis_inertial']))>1e-14:
        raise ValueError('Requires co-rotating atmosphere')
    rows=e['tower_jettison']['simulated_crew_qualification']['observations']
    start=cert['deadline']-cert['duration']
    impact=next(b for b in plant['released_bodies'] if b['name']=='CM_ESCAPE')['impact']
    gap=impact['seconds']-rows[-1]['seconds']
    if not 0<=gap<=.005 or not rows[-1]['seconds']>cert['deadline']:
        raise ValueError('Missing terminal interval')
    # Norm is convex along a linear segment. Include the entire first cell.
    height=1.+math.fsum((b['seconds']-a['seconds'])*.5*
        (math.hypot(*a['air_velocity_m_s'])+math.hypot(*b['air_velocity_m_s']))
        for a,b in pairwise(rows) if b['seconds']>start)
    if not profile[0]['altitude_m']<=0 or not height<=profile[-1]['altitude_m']:
        raise ValueError('Missing density coverage')
    densities=[]
    for a,b in pairwise(profile):
        x,y=a['altitude_m'],b['altitude_m']
        if y<=x:raise ValueError('Invalid atmosphere')
        if x>height:break
        densities.extend([a['density_kg_m3'],a['density_kg_m3']+
            (b['density_kg_m3']-a['density_kg_m3'])*min(1,(height-x)/(y-x))])
    rho=min(densities)
    if not math.isfinite(rho) or rho<=0:raise ValueError('Invalid density')
    return dict(bound(e,cert,rho,center_inertia=True),height_upper_m=height,
                terminal_gap_s=gap,assumed_last_height_upper_m=1.)
