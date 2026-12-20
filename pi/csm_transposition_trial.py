"""Engineering transposition trial after CSM withdrawal, independent of AGC control.

Body +X points toward each port. LM remains fixed to carrier, so the
drogue lever arm is measured from the carrier COM. Estimated ideal averaged
RCS shares two 445 N jet equivalents between translation and rotation,
1.5 m effective arm, 285 s Isp. Fuel is distributed like initial mass.
"""
import math
from types import SimpleNamespace
from gravity_field import GravityField
from rigid_body import RigidBody, cross, plus, scaled, mv
from reference_frames import rotate, inverse, multiply
from spacecraft_docking import configuration, DockingJoint


def sub(a,b):
    return [x-y for x,y in zip(a,b,strict=True)]


def command(a,b,offset,approach,mass):
    qa,qb=a.body.attitude,b.body.attitude
    err=multiply(inverse(qa),multiply(qb,[0.,0.,1.,0.]))
    rot=scaled(err[1:],math.copysign(2.,err[0]))
    rate=rotate(inverse(qa),rotate(qb,b.body.rate))
    desired=plus(rate,scaled(rot,min(.12,.045/max(math.hypot(*rot),1e-12))))
    torque=mv(a.body.inertia,scaled(sub(desired,a.body.rate),.32))
    arm=rotate(qb,offset)
    delta=rotate(inverse(qb),sub(sub(a.position,b.position),arm))
    relative=rotate(inverse(qb),sub(sub(a.velocity,b.velocity),cross(rotate(qb,b.body.rate),arm)))
    # During the turn hold the withdrawal distance. Close at a constant
    # axial speed after alignment and damp lateral error on both axes.
    demand=[-.065 if approach else -.05*(delta[0]-13.2),-.08*delta[1],-.08*delta[2]]
    if approach:
        relative=sub(relative,cross(b.body.rate,[delta[0],0.,0.]))
    force=rotate(qb,scaled(sub(demand,relative),mass*.2))
    effort=sum(map(abs,rotate(inverse(qa),force)))+sum(map(abs,torque))/1.5
    duty=890./max(890.,effort)
    return scaled(force,duty),scaled(torque,duty),effort*duty,math.hypot(*rot),math.dist(rate,a.body.rate)


def trial(state,end,config,dt=.02,fuel_kg=100.,latch=True):
    if dt not in (.01,.02) or not math.isfinite(fuel_kg) or not 0<=fuel_kg<=100:
        raise ValueError('Invalid step or RCS budget')
    if not state['lm_attached'] or abs(end['seconds']-state['seconds']-60)>1e-7:
        raise ValueError('Attached carrier at withdrawal plus 60 s required')
    g=GravityField(config['mu_m3_s2'],config['radius_m'],config['gravity'])
    a,b=[SimpleNamespace(body=RigidBody(p['inertia_kg_m2'],end['attitudes'][i],end['rates'][i]),
         position=end['positions'][i][:],velocity=end['velocities'][i][:],mass=p['mass_kg'])
         for i,p in enumerate((state['csm'],state['carrier']))]
    offset=rotate(inverse(b.body.attitude),sub(end['positions'][2],b.position))
    expected=rotate(inverse(state['carrier']['body_to_inertial']),
                    sub(state['attached_lm']['position_m'],state['carrier']['position_m']))
    if math.dist(expected,offset)>1e-6 or math.dist(sub(end['velocities'][2],b.velocity),
            rotate(b.body.attitude,cross(b.body.rate,offset)))>1e-7:
        raise ValueError('Inconsistent attached LM')
    c=configuration()
    c.update(drogue_body_m=plus(offset,[2.,0.,0.]),drogue_axis=[1.,0.,0.])
    joint=DockingJoint(c)
    joint.latch_available[0]=latch
    start=None
    used=peak=moment=0.
    trace=[]
    for i in range(round(300/dt)):
        t=a.seconds=b.seconds=end['seconds']+i*dt
        f,m,effort,angle,rate=command(a,b,offset,start is not None,a.mass)
        distance=math.dist(sub(a.position,b.position),rotate(b.body.attitude,offset))
        if start is None:
            if distance<10.:
                raise ValueError('Lost turn clearance')
            if angle<.005 and rate<.001:
                start=t
        fb=mb=[0.]*3
        if start is not None:
            if joint.phase=='captured' and t-joint.events[0]['seconds']>=4.:
                joint.command_retract(t)
            loads=joint.evaluate(a,b,dt)
            if joint.phase!='open':
                (f,m),(fb,mb)=loads
                effort=0.
                moment=max(moment,math.hypot(*joint.last['internal_moment_residual_nm']))
        if i%round(1/dt)==0 or joint.phase=='hard_docked':
            trace.append(dict(seconds=t,distance_m=distance,attitude_error=angle,rate_error=rate,
                phase=joint.phase,used_kg=used,positions=[a.position,b.position],
                velocities=[a.velocity,b.velocity],attitudes=[a.body.attitude,b.body.attitude],
                rates=[a.body.rate,b.body.rate]))
        if joint.phase=='hard_docked':
            break
        dm=effort*dt/(285.*9.80665)
        used+=dm
        if used>fuel_kg:
            raise ValueError('RCS budget exhausted')
        peak=max(peak,effort)
        for vehicle,force,torque,loss in ((a,f,m,dm),(b,fb,mb,0.)):
            acc=scaled(force,1./(vehicle.mass-loss*.5))
            half=plus(vehicle.velocity,scaled(plus(g.acceleration(vehicle.position),acc),dt*.5))
            vehicle.position=plus(vehicle.position,scaled(half,dt))
            vehicle.velocity=plus(half,scaled(plus(g.acceleration(vehicle.position),acc),dt*.5))
            if loss>1e-10:
                vehicle.body.step_mass_flow(dt,torque,[scaled(row,1.-loss/vehicle.mass) for row in vehicle.body.inertia])
            else:
                vehicle.body.step(dt,torque)
            vehicle.mass-=loss
    else:
        raise ValueError('No hard dock within 300 seconds')
    return dict(start_approach_s=start,trace=trace,joint=joint.snapshot(),fuel_used_kg=used,
                peak_effort_n=peak,moment_residual_nm=moment,flight_control_verified=False,
                lm_attached=True,scope=__doc__)
