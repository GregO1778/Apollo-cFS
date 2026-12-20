"""Independent coast integration; positions are inertial SI. No non-gravity loads."""
import math

def acceleration(p,mu,g):
    r=math.hypot(*p)
    pole=g['axis_inertial']
    n=[x/r for x in p]
    u=math.fsum(x*y for x,y in zip(pole,n))
    ratio=g['reference_radius_m']/r
    radial=-1.
    axial=0.
    for j,v,d in ((2,(3*u*u-1)/2,3*u),(3,(5*u**3-3*u)/2,(15*u*u-3)/2),
                  (4,(35*u**4-30*u*u+3)/8,(35*u**3-15*u)/2)):
        factor=g['j'+str(j)]*ratio**j
        radial+=factor*((j+1)*v+u*d)
        axial-=factor*d
    return [mu/(r*r)*(radial*x+axial*z) for x,z in zip(n,pole)]

def propagate(start,end,mu,g,step):
    if not (0<step<=8 and start[0]<end and mu>0):raise ValueError('Invalid arc')
    t=start[0]
    state=start[1:]
    def rate(x):return x[3:]+acceleration(x[:3],mu,g)
    while t<end:
        dt=min(step,end-t)
        if t+dt==t:raise ValueError('Step below clock resolution')
        def offset(k,h):return [x+h*y for x,y in zip(state,k)]
        a=rate(state)
        b=rate(offset(a,dt/2))
        c=rate(offset(b,dt/2))
        d=rate(offset(c,dt))
        state=offset([w+2*x+2*y+z for w,x,y,z in zip(a,b,c,d)],dt/6)
        t+=dt
    return state

def audit(cfg,rows):
    if len(rows)!=13401 or any(len(r)!=7 or not all(map(math.isfinite,r)) or abs(r[0]-i)>.005 for i,r in enumerate(rows)):
        raise ValueError('Invalid trajectory')
    mu=cfg['mu_m3_s2']
    g=cfg['gravity']
    def delta(x,y):return [math.dist(x[:3],y[:3]),math.dist(x[3:],y[3:])]
    results=[]
    for i,j in [(850,11450),(11950,13400)]:
        def run(h,m=mu,model=g):return propagate(rows[i],rows[j][0],m,model,h)
        reference=run(1.)
        error=delta(reference,run(2.))
        if error[0]>.01 or error[1]>.00001:raise ValueError('Coast refinement exceeded')
        results.append(dict(start=i,end=j,refinement=error,recorded_residual=delta(reference,rows[j][1:]),
            mu_ppm=[delta(reference,run(1.,mu*(1+s*1e-6))) for s in (-1,1)],
            j2_percent=[delta(reference,run(1.,model=dict(g,j2=g['j2']*(1+s*.01)))) for s in (-1,1)]))
    return results


def residuals(cfg,rows):
    """One-second velocity residuals, including unobserved forces and sampling error."""
    mu=cfg['mu_m3_s2']
    g=cfg['gravity']
    out=[]
    for i,j in [(850,11450),(11950,13400)]:
        series=[]
        for a,b in zip(rows[i:j],rows[i+1:j+1]):
            dt=b[0]-a[0]
            if not .99<dt<1.01:raise ValueError('Missing velocity interval')
            free=propagate(a,b[0],mu,g,1.01)
            series.append((math.dist(free[3:],b[4:])/dt,a[0],dt,math.dist(free[:3],b[1:4])))
        out.append(dict(first=i,last=j,integrated_norm_m_s=math.fsum(x*h for x,t,h,d in series),
            peak_m_s2=max(series)[0],peak_s=max(series)[1],max_position_error_m=max(d for x,t,h,d in series)))
    return out
