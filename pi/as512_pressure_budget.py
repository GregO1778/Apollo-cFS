"""Fixed-path pressure sensitivity. No claim of measured weather uncertainty."""
import math

def pressure_range(rho, speed, fraction, wind):
    if not all(math.isfinite(x) and x>=0 for x in (rho,speed,fraction,wind)) or fraction>1:
        raise ValueError('Invalid uncertainty bound')
    return (.5*rho*(1-fraction)*max(0,speed-wind)**2,
            .5*rho*speed**2,.5*rho*(1+fraction)*(speed+wind)**2)

def audit(cfg,rows,fraction=.05,wind=10.):
    import bisect
    air=cfg['atmosphere']
    table=air['profile']
    z=[x['altitude_m'] for x in table]
    if len(rows)!=13401 or any(x>=y for x,y in zip(z,z[1:])):
        raise ValueError('Incomplete profile or path')
    from reference_surface import ReferenceSurface
    surf=ReferenceSurface(cfg['radius_m'],cfg['surface'])
    wx,wy,wz=air['angular_velocity_inertial_rad_s']
    peaks=[(-1,None)]*3
    for j,row in enumerate(rows):
        if len(row)!=7 or not all(map(math.isfinite,row)) or abs(row[0]-j)>.005:
            raise ValueError('Bad sample')
        x,y,r=row[1:4]
        h=surf.height(row[1:4])
        if not z[0]<=h<=z[-1]:raise ValueError('Outside profile')
        i=max(1,bisect.bisect_left(z,h))
        u=(h-z[i-1])/(z[i]-z[i-1])
        def mix(l,m):return l*(1-u)+m*u
        a,b=table[i-1:i+1]
        rho=mix(a['density_kg_m3'],b['density_kg_m3'])
        spin=[wy*r-wz*y,wz*x-wx*r,wx*y-wy*x]
        v=[s-t-mix(l,m) for s,t,l,m in zip(row[4:],spin,a['wind_inertial_m_s'],b['wind_inertial_m_s'])]
        speed=math.hypot(*v)
        q=pressure_range(rho,speed,fraction,wind)
        for idx,sign in [(0,-1),(2,1)]:
            along=max(-speed,sign*wind)
            perturbed=[x+along*x/speed for x in v] if speed else [along,0.,0.]
            test=.5*rho*(1+sign*fraction)*math.fsum(x*x for x in perturbed)
            if not math.isclose(test,q[idx],rel_tol=1e-11,abs_tol=1e-9):raise ValueError('Extremum mismatch')
        peaks=[max(old,(p,row[0])) for old,p in zip(peaks,q)]
    return dict(samples=len(rows),density_fraction=fraction,wind_ball_m_s=wind,
                lower_nominal_upper_pa_s=peaks,flight_calibrated=False)
