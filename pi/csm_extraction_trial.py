"""Engineering LM extraction from the carrier, keeping the CSM joint compliant.

The estimate uses an axial impulse at the LM center and 60 s clearance
propagation. Separation speed specifies the initial LM versus residual
carrier increment before the joint shares momentum with the CSM. Assumes
all adapter fasteners release together. No panel geometry or plume model.
"""
import math
from types import SimpleNamespace
from reference_frames import rotate,inverse
from rigid_body import RigidBody,separate,plus,scaled
from csm_stack_withdrawal import remainder
from csm_transposition_trial import sub
from gravity_field import GravityField
from release_balance import audit
from spacecraft_docking import DockingJoint,configuration


def propagate(x,f,t,g,dt):
    acc=scaled(f,1./x.mass)
    half=plus(x.velocity,scaled(plus(g.acceleration(x.position),acc),dt*.5))
    x.position=plus(x.position,scaled(half,dt))
    x.velocity=plus(half,scaled(plus(g.acceleration(x.position),acc),dt*.5))
    x.body.step(dt,t)


def settle(state,j,end,g,dt):
    """Require one continuous second of quiet contact at full stroke.

    Estimated guard for the study, using one tenth the joint tolerances.
    No position or velocity reset between hard latch and adapter release.
    """
    joint=DockingJoint(j['configuration'])
    joint.phase=j['phase']
    joint.stroke=j['stroke_m']
    joint.ring_latches=j['ring_latches'][:]
    pair=[]
    for i,p in enumerate((state['csm'],state['carrier'])):
        m=p['mass_kg']-(end['used_kg'] if i==0 else 0.)
        ii=[scaled(row,m/p['mass_kg']) for row in p['inertia_kg_m2']]
        pair.append(SimpleNamespace(mass=m,body=RigidBody(ii,end['attitudes'][i],end['rates'][i]),
                    position=end['positions'][i],velocity=end['velocities'][i]))
    quiet=None
    for i in range(round(30/dt)+1):
        now=end['seconds']+i*dt
        for x in pair:x.seconds=now
        loads=joint.evaluate(*pair,dt)
        z=joint.last
        gap=math.hypot(z['axial_gap_m'],z['lateral_gap_m'])
        speed=math.hypot(z['closing_m_s'],z['transverse_m_s'])
        if i==0 and gap>joint.config['hard_latch_position_m']:
            raise ValueError('Contact discontinuity')
        if gap<=.0002 and speed<=.0002 and max(z['axis_error_rad'],abs(z['clocking_error_rad']))<=math.radians(.05):
            if quiet is None:quiet=i
            if i-quiet>=round(1/dt):
                return dict(seconds=now,positions=[x.position for x in pair],velocities=[x.velocity for x in pair],
                    attitudes=[x.body.attitude for x in pair],rates=[x.body.rate for x in pair],
                    used_kg=end['used_kg'],delay_s=i*dt,gap_m=gap,speed_m_s=speed)
        else:
            quiet=None
        for x,(f,t) in zip(pair,loads,strict=True):
            propagate(x,f,t,g,dt)
    raise ValueError('Joint did not settle before extraction')


def extract(state,turn,config,dt=.02,push=.15):
    if dt not in (.02,.01) or not math.isfinite(push) or not 0<=push<=.3:
        raise ValueError('Invalid extraction parameters')
    j=turn['joint']
    end=turn['trace'][-1]
    if not (turn['lm_attached'] and state['lm_attached'] and j['phase']==end['phase']=='hard_docked'
            and j['ring_latches']==[True]*12 and j['fault'] is None and j['stroke_m']==.3
            and j['events'][-1]['seconds']==end['seconds'] and end['used_kg']==turn['fuel_used_kg']):
        raise ValueError('Verified hard dock required')
    g=GravityField(config['mu_m3_s2'],config['radius_m'],config['gravity'])
    carrier=state['carrier']
    lm=state['attached_lm']
    r=rotate(inverse(carrier['body_to_inertial']),sub(lm['position_m'],carrier['position_m']))
    if math.dist(j['configuration']['drogue_body_m'],plus(r,[2.,0.,0.]))>1e-6:
        raise ValueError('Drogue arm changed')
    end=settle(state,j,end,g,dt)
    m=lm['mass_kg']
    ii=lm['inertia_kg_m2']
    rem,ri,delta=remainder(carrier['mass_kg'],carrier['inertia_kg_m2'],m,ii,r)
    impulse=push*m*rem/(m+rem)
    sep=separate(m,rem,ii,ri,delta,r,[impulse,0.,0.],end['positions'][1],end['velocities'][1],
                 end['attitudes'][1],end['rates'][1])
    check=audit(dict(name='LM extraction',mechanics=sep))
    cfg=configuration()
    cfg.update(drogue_axis=[1.,0.,0.],drogue_body_m=[2.,0.,0.])
    joint=DockingJoint(cfg)
    joint.phase=j['phase']
    joint.ring_latches=j['ring_latches'][:]
    joint.stroke=j['stroke_m']
    joint.events=j['events'][:]
    cm=state['csm']
    mass=cm['mass_kg']-end['used_kg']
    if not 0<mass<=cm['mass_kg']:
        raise ValueError('Invalid mass')
    a=SimpleNamespace(mass=mass,body=RigidBody([scaled(row,mass/cm['mass_kg']) for row in cm['inertia_kg_m2']],
        end['attitudes'][0],end['rates'][0]),position=end['positions'][0],velocity=end['velocities'][0])
    b,c=[SimpleNamespace(mass=p['mass_kg'],body=RigidBody(p['inertia_kg_m2'],p['body_to_inertial'],p['body_rate_rad_s']),
        position=p['position_m'],velocity=p['velocity_m_s']) for p in (sep['retained'],sep['released'])]
    # Compare the physical drogue at the same epoch on either side of
    # release. The saved load sample can use a mid-step probe stroke.
    prior=plus(end['positions'][1],rotate(end['attitudes'][1],j['configuration']['drogue_body_m']))
    post=plus(b.position,rotate(b.body.attitude,cfg['drogue_body_m']))
    continuity=math.dist(prior,post)
    if continuity>1e-7:
        raise ValueError('Drogue position discontinuity')
    trace=[]
    peak=gap=0.
    for i in range(round(60/dt)+1):
        a.seconds=b.seconds=end['seconds']+i*dt
        loads=joint.evaluate(a,b,dt)
        residual=math.hypot(joint.last['axial_gap_m'],joint.last['lateral_gap_m'])
        if i==0 and residual>cfg['hard_latch_position_m']:
            raise ValueError('Contact discontinuity')
        peak=max(peak,math.hypot(*loads[0][0]))
        gap=max(gap,residual)
        if i%round(.2/dt)==0:
            trace.append(dict(seconds=a.seconds,positions=[x.position for x in (a,b,c)],
                velocities=[x.velocity for x in (a,b,c)],rates=[x.body.rate for x in (a,b,c)],
                attitudes=[x.body.attitude for x in (a,b,c)],distance=math.dist(b.position,c.position),
                joint_error_m=residual))
        if i==round(60/dt):
            break
        for x,(f,t) in zip((a,b,c),(*loads,([0.]*3,[0.]*3)),strict=True):
            propagate(x,f,t,g,dt)
    return dict(settled=end,trace=trace,peak_load_n=peak,max_joint_error_m=gap,release=check,drogue_jump_m=continuity,impulse_ns=impulse,
                mass_kg=[a.mass,b.mass,c.mass],joint=joint.snapshot(),scope=__doc__,
                gain_m=trace[-1]['distance']-trace[0]['distance'],original_control=False)
