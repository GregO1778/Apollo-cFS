"""Geocentric translunar coast diagnostic in inertial PACSS13.

The simulator starts at GRR. Use the existing Earth model throughout.
The state is the complete retained stack COM. No implicit extraction burn,
separation, lunar insertion, epoch retiming or onboard navigation correction.
"""
import json
import math
import hashlib
from pathlib import Path
from ephemeris_gravity import EphemerisGravity
from saturn_injection_validation import assess
from saturn_mission_reference import mission

# https://ssd.jpl.nasa.gov/astro_par.html, SI
BODIES={'301':('Moon',4.902800118e12),'10':('Sun',1.32712440041279419e20)}
PINS={'301': '8e22fdc424241eec0e4e4dd3c8919d884ab6f1951528a0ed7284fa76f19f1298', '10': '9d85d88c3a3d226f4cacde5276af2f9b618344ab66eca3577cacd1e7c95a1fea'}


def rotate(matrix,v):
    return [math.fsum(a*b for a,b in zip(row,v)) for row in matrix]


def validate_rotation(matrix):
    if len(matrix)!=3 or any(len(row)!=3 or not all(math.isfinite(x) for x in row) for row in matrix):
        raise ValueError('Three finite axes required')
    for i,row in enumerate(matrix):
        for j,x in enumerate(rotate(matrix,row)):
            if abs(x-int(i==j))>1e-12:
                raise ValueError('Nonorthogonal frame')
    a,b,c=matrix
    if sum(c[i]*(a[(i+1)%3]*b[(i+2)%3]-a[(i+2)%3]*b[(i+1)%3]) for i in range(3))<0:
        raise ValueError('Left handed frame')


def load(directory):
    folder=Path(directory)
    metadata=json.loads((folder/'orientation.json').read_bytes())
    if hashlib.sha256((folder/'orientation.json').read_bytes()).hexdigest()!='04a5626e7b97e8616022d844ec40404bfbe47ff154e82aa2cd2059f6b663f992':
        raise ValueError('Unverified orientation')
    matrix=metadata['icrf_to_pacss13']
    validate_rotation(matrix)
    m=mission()
    if metadata['epoch']!=m['range_time_zero_utc'] or metadata['grr_s']!=m['grr_range_seconds']:
        raise ValueError('Frame epoch mismatch')
    bodies=[]
    for code,(name,mu) in BODIES.items():
        source=(folder/(code+'.json')).read_bytes()
        if hashlib.sha256(source).hexdigest()!=PINS[code]:
            raise ValueError('Horizons response changed')
        text=json.loads(source)['result']
        for phrase in ['Target body name: '+name+' ('+code+')','Center body name: Earth (399)',
                       'Center-site name: BODY CENTER','Reference frame : ICRF','GEOMETRIC cartesian states',
                       'JDUT','Output units    : KM-S']:
            if phrase not in text:
                raise ValueError('Wrong ephemeris '+phrase)
        records=[]
        for i,line in enumerate(text.split('$$SOE')[1].split('$$EOE')[0].strip().splitlines()):
            cells=line.split(',')
            if abs(float(cells[0])-(2441658.5+i/24))>1e-8:
                raise ValueError('Missing hourly ephemeris')
            values=[float(x)*1000 for x in cells[2:8]]
            records.append(dict(seconds=i*3600-m['range_zero_gmt_seconds'],
                                position_m=rotate(matrix,values[:3]),velocity_m_s=rotate(matrix,values[3:])))
        if len(records)!=337:
            raise ValueError('Incomplete December 7-21 history')
        bodies.append(dict(name=name,mu_m3_s2=mu,records=records))
    return dict(frame='PACSS13',epoch=m['range_time_zero_utc'],bodies=bodies,
                provenance='JPL Horizons DE441 geometric geocentric vectors. Fixed GRR axes. No reference vehicle samples.')


def step(field,t,y,h):
    def f(at,v):
        return v[3:]+field.at(at).acceleration(v[:3])
    def offset(k,delta):
        return [x+delta*a for x,a in zip(y,k)]
    a=f(t,y)
    b=f(t+h/2,offset(a,h/2))
    c=f(t+h/2,offset(b,h/2))
    d=f(t+h,offset(c,h))
    return [x+h*(i+2*j+2*k+l)/6 for x,i,j,k,l in zip(y,a,b,c,d)]


def coast(record,ephemeris,dt,until=120*3600,*,stop_at_surface=False):
    if not assess(record)['passed']:
        raise ValueError('Requires successful controlled injection')
    if type(dt) not in (float,int) or not 0<dt<=120 or not math.isfinite(until):
        raise ValueError('Invalid integration bounds')
    config=record['configuration']
    p=record['plant']
    t=p['seconds']+mission()['grr_range_seconds']
    initial=t
    if not t<until:
        raise ValueError('Reversed time')
    if ephemeris['frame']!='PACSS13' or ephemeris['epoch']!=mission()['range_time_zero_utc'] or [b['name'] for b in ephemeris['bodies']]!=['Moon','Sun']:
        raise ValueError('Wrong gravity axes, epoch or body order')
    field=EphemerisGravity(config['mu_m3_s2'],config['radius_m'],config['gravity'],ephemeris)
    field.at(until)
    y=p['position_m']+p['velocity_m_s']
    if len(y)!=6 or not all(map(math.isfinite,y)):
        raise ValueError('Invalid injection endpoint')
    def sample(t,y):
        moon=next(field.at(t)._bodies())[1]
        return dict(range_s=t,state=y,moon_distance_m=math.dist(y[:3],moon),earth_distance_m=math.hypot(*y[:3]))
    first=best=last=sample(t,y)
    snapshots=[first]
    checkpoint=math.ceil(t/3600)*3600
    if checkpoint==t:checkpoint+=3600
    while t<until:
        h=min(dt,until-t,checkpoint-t)
        if t+h==t:raise ValueError('No clock advance')
        old=y
        y=step(field,t,y,h)
        current=sample(t+h,y)
        if current['earth_distance_m']<=config['radius_m'] or current['moon_distance_m']<=1737400:
            if not stop_at_surface:
                raise ValueError('Surface reached during vacuum coast')
            body,radius=('earth',config['radius_m']) if current['earth_distance_m']<=config['radius_m'] else ('moon',1737400)
            key=body+'_distance_m'
            if last[key]<=radius:
                raise ValueError('Initial condition below surface')
            lo,hi=0.,h
            for _ in range(45):
                mid=(lo+hi)/2
                if sample(t+mid,step(field,t,old,mid))[key]<=radius:
                    hi=mid
                else:
                    lo=mid
            hit=sample(t+hi,step(field,t,old,hi))
            return dict(dt=dt,start=first,end=hit,nearest=min(best,hit,key=lambda q:q['moon_distance_m']),
                        hourly=snapshots,surface=body,radius_m=radius,completed=False,
                        retained_stack_mass_properties=p['mass_properties'],controlled_arrival=False,
                        historical_trajectory_validated=False)
        if current['moon_distance_m']<best['moon_distance_m']:
            best=current
        elif last is best and best is not first:
            # Search around the local minimum with fixed incoming state.
            a,b=-min(dt,t-initial),h
            for _ in range(40):
                u=a+(b-a)/3
                v=b-(b-a)/3
                if sample(t+u,step(field,t,old,u))['moon_distance_m']<sample(t+v,step(field,t,old,v))['moon_distance_m']:
                    b=v
                else:a=u
            z=(a+b)/2
            refined=sample(t+z,step(field,t,old,z))
            if refined['moon_distance_m']<best['moon_distance_m']:best=refined
        t+=h
        last=current
        if t==checkpoint:
            snapshots.append(current)
            checkpoint+=3600
    return dict(dt=dt,start=first,end=last,nearest=best,hourly=snapshots,
                retained_stack_mass_properties=p['mass_properties'],controlled_arrival=False,
                mission_continuity_verified=False)


def origin_state(body,t):
    """Differentiate the position interpolant, including nonuniform knot times.

    At an interior knot, acceleration is the right-hand derivative. Hermite
    positions and velocities are continuous but acceleration need not be.
    """
    import bisect
    rows=body['records']
    times=[r['seconds'] for r in rows]
    if not times[0]<=t<=times[-1] or len(rows)<2:
        raise ValueError('Missing origin ephemeris')
    i=min(len(rows)-2,bisect.bisect_right(times,t)-1)
    a,b=rows[i:i+2]
    h=times[i+1]-times[i]
    u=(t-times[i])/h
    state=[]
    for x,y,v,w in zip(a['position_m'],b['position_m'],a['velocity_m_s'],b['velocity_m_s']):
        q=3*(y-x)-h*(2*v+w)
        r=2*(x-y)+h*(v+w)
        state.append((x+u*(v*h+u*(q+r*u)),v+u*(2*q+3*r*u)/h,(2*q+6*r*u)/h**2))
    return [list(values) for values in zip(*state)]


def lunar_frame(config,ephemeris):
    """Express geocentric ephemerides in nonrotating Moon-centred axes."""
    if [b['name'] for b in ephemeris['bodies']]!=['Moon','Sun']:
        raise ValueError('Unexpected ephemeris bodies')
    moon,sun=ephemeris['bodies']
    earth_rows=[]
    sun_rows=[]
    if len(moon['records'])!=len(sun['records']):
        raise ValueError('Incomplete paired ephemerides')
    for m,s in zip(moon['records'],sun['records']):
        if m['seconds']!=s['seconds']:
            raise ValueError('Inconsistent origin epochs')
        earth=dict(seconds=m['seconds'])
        light=dict(seconds=m['seconds'])
        for k in ('position_m','velocity_m_s'):
            earth[k]=[-x for x in m[k]]
            light[k]=[x-y for x,y in zip(s[k],m[k])]
        earth_rows.append(earth)
        sun_rows.append(light)
    table=dict(ephemeris,bodies=[dict(name='Earth',mu_m3_s2=config['mu_m3_s2'],records=earth_rows),
                                 dict(sun,records=sun_rows)])
    return EphemerisGravity(moon['mu_m3_s2'],1737400.,None,table)


def arrival(record,ephemeris,sample):
    """Quantify the coordinate handoff without modifying either spacecraft."""
    config=record['configuration']
    earth=EphemerisGravity(config['mu_m3_s2'],config['radius_m'],config['gravity'],ephemeris)
    moon=lunar_frame(config,ephemeris)
    t=sample['range_s']
    pos,vel,acc=origin_state(ephemeris['bodies'][0],t)
    shift=pos+vel
    y=sample['state']
    if len(y)!=6 or not all(map(math.isfinite,y)):
        raise ValueError('Invalid transfer state')
    relative=[x-u for x,u in zip(y,shift)]
    p,v=relative[:3],relative[3:]
    if math.hypot(*p)<=moon.radius:
        raise ValueError('Moon intersection')
    a0=earth.at(t).acceleration(y[:3])
    a1=moon.at(t).acceleration(p)
    g0=earth.at(t).gradient(y[:3])
    g1=moon.at(t).gradient(p)
    return dict(range_s=t,moon_centered_state=relative,axes=ephemeris['frame'],
                altitude_m=math.hypot(*p)-moon.radius,relative_speed_m_s=math.hypot(*v),
                two_body_energy_j_kg=sum(x*x for x in v)/2-moon.mu/math.hypot(*p),
                position_roundtrip_m=math.dist(y[:3],[x+u for x,u in zip(p,pos)]),
                velocity_roundtrip_m_s=math.dist(y[3:],[x+u for x,u in zip(v,vel)]),
                acceleration_residual_m_s2=math.dist(a1,[x-u for x,u in zip(a0,acc)]),
                gradient_residual_s2=max(abs(x-y) for r,s in zip(g0,g1) for x,y in zip(r,s)),
                scope='Retained-stack COM. Point-mass Moon and third bodies. No insertion burn or controller handoff.')
