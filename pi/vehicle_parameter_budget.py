"""R3.4 component cross-checks. Physical uncertainty is distinct from solver error."""
import math
from fractions import Fraction
from itertools import product


def extrema(values):
    """Exact range and maximum slope of a quadratic on the unit interval."""
    if len(values)!=3 or any(type(x) not in (float,int) or not math.isfinite(x) for x in values):
        raise ValueError('Three finite ordinates required')
    c,m,z = map(lambda x: Fraction(str(x)),values)
    a = 2*(z+c-2*m)
    b = z-a-c
    points = [c,z]
    if a and 0 < -b/(2*a) < 1:
        points.append(c-b*b/(4*a))
    return dict(minimum=float(min(points)),maximum=float(max(points)),
                max_slope=float(max(abs(b),abs(2*a+b))))


def lm_properties():
    from lm_control_data import MASS_POINTS, mass_properties, verify_source
    verify_source()
    points=MASS_POINTS['descent']
    if [p[0] for p in points]!=[0,.5,1]:
        raise ValueError('Unknown mass polynomial knots')
    def flat(m,r,I):
        return dict(zip(['kg','x','y','z','xx','xy','xz','yy','yz','zz'],
                        [m,*r,I[0][0],I[0][1],I[0][2],I[1][1],I[1][2],I[2][2]]))
    rows=[flat(*p[1:]) for p in points]
    bounds={k:extrema([row[k] for row in rows]) for k in rows[0]}
    # For each symmetric tensor, bound eigenvalues by diagonal dominance.
    # Triangle inequalities follow from positive definiteness of tr(I)/2 E - I.
    def dominance(inverse):
        margins=[]
        for axis in 'xyz':
            def diagonal(row):
                x=row[axis*2]
                return (row['xx']+row['yy']+row['zz'])/2-x if inverse else x
            diagonal_min=extrema(list(map(diagonal,rows)))['minimum']
            off=[bounds[''.join(sorted(axis+k))] for k in 'xyz' if k!=axis]
            margins.append(diagonal_min-sum(max(abs(x['minimum']),abs(x['maximum'])) for x in off))
        return min(margins)
    margins=[dominance(False),dominance(True)]
    if min(margins)<=0:
        raise ValueError('Cannot certify inertia over load range')
    errors=dict.fromkeys(bounds,0.)
    for i in range(257):
        f=Fraction(i,256)
        actual=mass_properties('descent',float(f))
        sample=flat(actual['mass_kg'],actual['com_station_m'],actual['inertia_kg_m2'])
        for k in errors:
            a,b,c=[Fraction(str(row[k])) for row in rows]
            ref=a+2*f*(b-a)+f*(2*f-1)*(a-2*b+c)
            errors[k]=max(errors[k],abs(sample[k]-float(ref)))
    return dict(bounds=bounds,minimum_tensor_margins_kg_m2=margins,roundoff=errors,
                scope='GSOP 1968 nominal, full RCS. Slopes per unit main propellant fraction.')


def potential(position,c):
    r=math.hypot(*position)
    g=c['gravity']
    u=sum(x*y for x,y in zip(position,g['axis_inertial']))/r
    ratio=g['reference_radius_m']/r
    prev,cur=1.,u
    total=1.
    for n in (2,3,4):
        prev,cur=cur,((2*n-1)*u*cur-(n-1)*prev)/n
        total-=g.get('j'+str(n),0.)*ratio**n*cur
    return c['mu_m3_s2']*total/r


def saturn(c):
    from saturn_flight import SaturnFlight
    plant=SaturnFlight(c)
    masses=plant._masses()
    total=math.fsum(masses.values())
    assembly=plant._properties(masses)
    geometry=c['geometry']
    def station(k):
        return geometry[k]['center_body_m']
    center=[math.fsum(station(k)[i]*m for k,m in masses.items())/total for i in range(3)]
    # Independent pairwise variance identity avoids computing COM lever arms.
    def component(i,j):
        terms=[m*geometry[k]['inertia_per_kg_m2'][i][j] for k,m in masses.items()]
        for k,m in masses.items():
            for h,n in masses.items():
                delta=[x-y for x,y in zip(station(k),station(h))]
                d2=sum(x*x for x in delta) if i==j else 0
                terms.append(m*n*(d2-delta[i]*delta[j])/(2*total))
        return math.fsum(terms)
    diff=max(abs(component(i,j)-assembly['inertia'][i][j]) for i,j in product(range(3),repeat=2))
    com_error=math.dist(center,assembly['center'])
    gravity={}
    for h in (1000,100,10):
        worst=0.
        for direction,radius in product(([1,0,0],[0,1,0],[0,0,1],[1,2,3]),(6400000,6600000,8000000)):
            position=[v*radius/math.hypot(*direction) for v in direction]
            a=plant.gravity.acceleration(position)
            for i in range(3):
                def p(dx):
                    v=position[:]
                    v[i]+=dx
                    return potential(v,c)
                worst=max(worst,abs(a[i]-(p(h)-p(-h))/(2*h)))
        gravity[str(h)]=worst
    profile=c['atmosphere']['profile']
    density_error=0.
    for left,right in zip(profile,profile[1:]):
        mid=(left['altitude_m']+right['altitude_m'])/2
        # Use the actual geodetic height to avoid assuming a spherical surface.
        pos=[c['radius_m']+mid,0.,0.]
        for _ in range(5):
            pos[0]+=mid-plant.surface.height(pos)
        rho,_=plant.atmosphere.air_state(pos,[0.,0.,0.])
        density_error=max(density_error,abs(rho-(left['density_kg_m3']+right['density_kg_m3'])/2))
    return dict(total_kg=total,center_m=center,com_error_m=com_error,inertia_error_kg_m2=diff,
                gravity_difference_m_s2=gravity,density_midpoint_error_kg_m3=density_error,
                components=masses,scope='Initial assembly, potential gradient and atmosphere interpolation checks only')


def thrust():
    from descent_engine import DescentEngine
    from lm_control_data import descent_engine_configuration
    cfg=descent_engine_configuration()
    lo=cfg['minimum_fraction']*cfg['max_thrust_n']
    tau=cfg['response_s']
    table=cfg['isp_curve']
    def flow(force):
        for (x,y),(u,v) in zip(table,table[1:]):
            if x<=force<=u:
                return force/(9.80665*((u-force)*y+(force-x)*v)/(u-x))
        raise ValueError('Force outside Isp curve')
    summary=[]
    for pulses in (1,500,1500,2900):
        hi=lo+pulses*cfg['fraction_per_pulse']*cfg['max_thrust_n']
        if hi>=cfg['max_thrust_n']:
            raise ValueError('Non-eroding partial throttle only')
        initial=3-cfg['ignition_delay_s']
        exact=initial*lo+hi*3+(lo-hi)*tau*(-math.expm1(-3/tau))
        # F/Isp(F) is monotone on each linear segment (derivative has
        # constant sign). Include every table knot crossed by the step.
        n=8192
        grid=[3*i/n for i in range(n+1)]
        grid.extend(-tau*math.log((hi-x)/(hi-lo)) for x,y in table if lo<x<hi+(lo-hi)*math.exp(-3/tau))
        grid.sort()
        rates=[flow(hi+(lo-hi)*math.exp(-t/tau)) for t in grid]
        lower=initial*flow(lo)+math.fsum((b-a)*min(x,y) for a,b,x,y in zip(grid,grid[1:],rates,rates[1:]))
        upper=initial*flow(lo)+math.fsum((b-a)*max(x,y) for a,b,x,y in zip(grid,grid[1:],rates,rates[1:]))
        tests=[]
        for dt in (.02,.01,.005):
            engine=DescentEngine(cfg)
            impulse=burned=0.
            for i in range(round(6/dt)):
                state=dict(channel30=0,throttle=dict(positive=pulses if i>=round(3/dt) else 0,negative=0,zero=0))
                force,used=engine.step(dt,state,True,7977.8-burned)
                impulse+=dt*force
                burned+=used
            tests.append(dict(dt=dt,impulse_error_ns=abs(impulse-exact),fuel_kg=burned,
                              fuel_error_bound_kg=max(abs(lower-burned),abs(upper-burned))))
        summary.append(dict(pulses=pulses,flow_integral_kg=[lower,upper],impulse_ns=exact,tests=tests))
    return summary


def gear():
    from landing_gear import LandingGear
    # Same synthetic geometry as the Luminary descent bench. Flat ground
    # isolates the contact law from curvature, yaw and terrain interpolation.
    cfg=dict(feet_body_m=[[-3,y,z] for y,z in ((2,2),(2,-2),(-2,-2),(-2,2))],
             stiffness_n_m=50000,damping_n_s_m=5000,friction_coefficient=.8,
             friction_transition_m_s=.1,maximum_stroke_m=.8,surface_rotation_rad_s=[0,0,0],
             owner='retained',provenance='Estimated LM descent bench, centered flat touchdown')
    class Plane:
        def contact(self,p,t):
            return dict(clearance_m=p[0]-1737400,normal=[1.,0.,0.],velocity_m_s=[0.,0.,0.])
    result=[]
    for mass,velocity in product((7047.5,11036.4,15025.3),(.5,1.,2.)):
        model=LandingGear(cfg)
        gravity=4.9028e12/1737400**2
        w2=4*cfg['stiffness_n_m']/mass
        decay=2*cfg['damping_n_s_m']/mass
        wd=math.sqrt(w2-decay**2)
        static=gravity/w2
        def depth(t):
            return static+math.exp(-decay*t)*(-static*math.cos(wd*t)+(velocity-decay*static)*math.sin(wd*t)/wd)
        # First root of the damped oscillator velocity.
        peak=math.atan2(velocity*wd,decay*velocity-gravity)/wd
        runs=[]
        for dt in (.02,.01,.005,.0025):
            x=0.
            v=velocity
            error=0.
            for i in range(math.floor(peak/dt)):
                load=model.forces([1737403-x,0,0],[-v,0,0],[1,0,0,0],[0,0,0],1737400,dt,mass,Plane())
                if math.hypot(*load['torque_body_nm'])>1e-7:
                    raise ValueError('Unexpected asymmetric loading')
                v+=dt*(gravity-load['force_body_n'][0]/mass)
                x+=dt*v
                error=max(error,abs(x-depth((i+1)*dt)))
            runs.append(dict(dt=dt,maximum_sample_error_m=error))
        result.append(dict(mass=mass,velocity=velocity,peak_m=depth(peak),stroke_margin_m=.8-depth(peak),runs=runs))
    return result
