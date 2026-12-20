"""Conditional height loss before full opening. No release authorization."""
from math import hypot, isfinite
from itertools import product


def loss(down, horizontal, mass, density, area, step, method):
    if (not all(isfinite(x) for x in (down,horizontal,mass,density,area,step))
            or min(down,horizontal,area)<0 or mass<=130 or density<=0
            or not .0001<=step<=.05 or method not in ('midpoint','rk4')):
        raise ValueError('Invalid descent inputs')
    # Timed bench only. Split at each mass discontinuity and canopy ramp.
    state=(0.,down,horizontal)
    knots=(0.,.5,2.,2.7,5.,6.,6.7,12.,12.7,16.,16.7)
    def shift(y,k,h):
        return tuple(a+h*b for a,b in zip(y,k))
    for start,end in zip(knots,knots[1:]):
        n=round((end-start)/step)
        dt=(end-start)/n
        retained=mass-90*(start>=.5)-40*(start>=5)
        def rhs(t,y):
            def ramp(epoch):
                return min(1.,max(0.,(t-epoch)/.7))
            canopy=(130*ramp(2) if start<5 else
                    3*.8805093731883628*(200*ramp(6)+800*ramp(12)+3200*ramp(16)))
            _,w,u=y
            k=density*(area+canopy*.3048**2)*hypot(w,u)/(2*retained)
            return w,9.81-k*w,-k*u
        for i in range(n):
            t=start+i*dt
            a=rhs(t,state)
            b=rhs(t+dt/2,shift(state,a,dt/2))
            if method=='midpoint':
                state=shift(state,b,dt)
            else:
                c=rhs(t+dt/2,shift(state,b,dt/2))
                d=rhs(t+dt,shift(state,c,dt))
                state=shift(state,[(p+2*q+2*r+s)/6 for p,q,r,s in zip(a,b,c,d)],dt)
        if end==16:
            event=state[0]
    return event,state[0]


def envelope(state):
    rows=[]
    for area,mass,rho in product((0,10,15,20,25),(5225,5500,5775),(1.1,1.225)):
        args=(state['down'],state['horizontal'],mass,rho,area)
        a,b=loss(*args,.01,'rk4')
        finer=loss(*args,.005,'rk4')
        other=loss(*args,.005,'midpoint')
        spread=max(abs(x-y) for pair in (other,finer) for x,y in zip((a,b),pair))
        if spread>.01:
            raise ValueError('Methods differ by over one centimetre')
        rows.append(dict(area_m2=area,mass_kg=mass,density=rho,event_loss_m=a,
                         inflation_loss_m=b,shortfall_m=a-state['height'],spread_m=spread))
    return rows
