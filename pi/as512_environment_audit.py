"""Independent environment checks at recorded AS512 payload points."""
import bisect
import cmath
import math
from gravity_field import GravityField
from reference_surface import ReferenceSurface
from saturn_atmosphere import SaturnAtmosphere

def gradient(p,mu,g,h):
    # Complex-step derivative of the positive geopotential, using
    # explicit Legendre polynomials independent of the runtime recurrence.
    out=[]
    for k in range(3):
        q=list(p)
        q[k]+=1j*h
        r=cmath.sqrt(sum(x*x for x in q))
        u=sum(a*b for a,b in zip(q,g['axis_inertial']))/r
        v=g['reference_radius_m']/r
        potential=mu/r*(1-g['j2']*v**2*(3*u*u-1)/2
            -g['j3']*v**3*(5*u**3-3*u)/2
            -g['j4']*v**4*(35*u**4-30*u**2+3)/8)
        out.append(potential.imag/h)
    return out

def audit(cfg,rows):
    mu=cfg['mu_m3_s2']
    g=cfg['gravity']
    field=GravityField(mu,cfg['radius_m'],g)
    surface=ReferenceSurface(cfg['radius_m'],cfg.get('surface'))
    atmosphere=SaturnAtmosphere(cfg['atmosphere'],surface)
    profile=cfg['atmosphere']['profile']
    z=[r['altitude_m'] for r in profile]
    wx,wy,wz=cfg['atmosphere']['angular_velocity_inertial_rad_s']
    if len(rows)!=13401:raise ValueError('Incomplete sample history')
    maxima=[0.]*5
    peak=(0.,0.)
    for n,row in enumerate(rows):
        if len(row)!=7 or not all(map(math.isfinite,row)) or abs(row[0]-n)>.005:
            raise ValueError('Malformed or missing one-second observation')
        p=row[1:4]
        v=row[4:]
        height=surface.height(p)
        if not z[0]<=height<=z[-1]:raise ValueError('Unsupported altitude')
        k=max(1,bisect.bisect_left(z,height))
        u=(z[k]-height)/(z[k]-z[k-1])
        def mix(a,b):return u*a+(1-u)*b
        a,b=profile[k-1:k+1]
        x,y,r=p
        spin=[wy*r-wz*y,wz*x-wx*r,wx*y-wy*x]
        rel=[s-t-mix(l,m) for s,t,l,m in zip(v,spin,a['wind_inertial_m_s'],b['wind_inertial_m_s'])]
        rho,w=atmosphere.air_state(p,v)
        peak=max(peak,(.5*rho*math.hypot(*w)**2,row[0]))
        grad=gradient(p,mu,g,1e-4)
        errors=[math.dist(field.acceleration(p),grad),math.dist(gradient(p,mu,g,1e-8),grad),
                abs(rho-mix(a['density_kg_m3'],b['density_kg_m3'])),
                abs(atmosphere.pressure(p)-mix(a['pressure_pa'],b['pressure_pa'])),math.dist(rel,w)]
        if any(not math.isfinite(e) or e>tol for e,tol in zip(errors,[1e-10,1e-10,1e-12,1e-8,1e-9])):
            raise ValueError((n,errors))
        maxima=list(map(max,maxima,errors))
    return dict(samples=len(rows),peak_sample_pa=peak[0],peak_epoch_s=peak[1],
        max_errors=dict(zip(['gravity_m_s2','refinement_m_s2','density_kg_m3','pressure_pa','wind_m_s'],maxima)),
        scope='Same altitude frame and coefficients. Sampled implementation check only.',flight_calibrated=False)
