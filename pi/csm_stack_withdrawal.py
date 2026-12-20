"""Estimated CSM withdrawal. The LM remains mechanically attached to the carrier."""
import math
from csm_source_mass_fit import FULL_MASS, nominal
from lm_control_data import mass_properties
from rigid_body import parallel_axis, physical_inertia, separate, tensor
from saturn_payload_partition import split
from release_balance import audit


def remainder(total, inertia, component, own, offset):
    rest=total-component
    if not 0 < component < total:
        raise ValueError('Invalid residual mass')
    delta=[-v*total/rest for v in offset]
    term=parallel_axis(component*rest/total,delta)
    residual=[[v-own[i][j]-term[i][j] for j,v in enumerate(row)]
              for i,row in enumerate(inertia)]
    physical_inertia(residual)
    tensor(residual)
    return rest,residual,delta


def withdraw(record,spacing_m,push_m_s):
    if (any(type(x) not in (int,float) or not math.isfinite(x) for x in (spacing_m,push_m_s))
            or spacing_m<=0 or push_m_s<0):
        raise ValueError('Invalid separation geometry or speed')
    p=record['plant']
    if p['fault'] or p['propulsion']['fault'] or p['cm_control']['source']!='LVDC':
        raise ValueError('Invalid Saturn handoff')
    payload=split(record,0)['mechanics']['retained']
    lm=mass_properties('descent',1.)
    m=lm['mass_kg']
    pm=payload['mass_kg']
    cm=FULL_MASS
    fit=nominal(cm)['inertia']
    ci=[[x if i==j else 0. for j in range(3)] for i,x in enumerate(fit)]
    # Estimate the adapter centroid in the LM transverse plane.
    x=spacing_m*(pm-cm)/pm
    rest,ri,_=remainder(pm,payload['inertia_kg_m2'],cm,ci,[x,0.,0.])
    adapter,ai,_=remainder(rest,ri,m,lm['inertia_kg_m2'],[0.,0.,0.])
    props=p['mass_properties']
    offset=[a-b for a,b in zip(record['configuration']['geometry']['payload']['center_body_m'],props['center'])]
    offset[0]+=x
    carrier,bi,d=remainder(props['mass'],props['inertia'],cm,ci,offset)
    impulse=cm*carrier/props['mass']*push_m_s
    mech=separate(cm,carrier,ci,bi,d,offset,[impulse,0.,0.],
                  p['position_m'],p['velocity_m_s'],p['body']['body_to_inertial'],p['body']['body_rate_rad_s'])
    check=audit(dict(name='CSM withdrawal',mechanics=mech))
    body=mech['released']
    lm_offset=[a-b*cm/props['mass'] for a,b in zip(offset,d)]
    lm_offset[0]-=spacing_m
    booster,bj,delta=remainder(carrier,bi,m,lm['inertia_kg_m2'],lm_offset)
    attached=separate(m,booster,lm['inertia_kg_m2'],bj,delta,[0.]*3,[0.]*3,
                      body['position_m'],body['velocity_m_s'],body['body_to_inertial'],body['body_rate_rad_s'])
    check_lm=audit(dict(name='attached LM kinematics',mechanics=attached))
    return dict(seconds=p['seconds'],csm=mech['retained'],carrier=body,
                attached_lm=attached['retained'],adapter_group_kg=adapter,adapter_inertia=ai,
                spacing_m=spacing_m,push_m_s=push_m_s,linear_impulse_ns=impulse,
                checks=[check,check_lm],lm_attached=True,flight_calibrated=False,
                scope='1968 nominal full loads, aligned axes, axial impulse through CSM center. LM is part of carrier mass. No extraction.')


def drift(state,config,step_s=.02):
    """First minute of free drift, using the same Earth gravity model."""
    from gravity_field import GravityField
    from reference_frames import inverse,rotate
    from rigid_body import RigidBody,cross
    if not state['lm_attached'] or step_s not in (.01,.02):
        raise ValueError('Attached LM and tested time step required')
    gravity=GravityField(config['mu_m3_s2'],config['radius_m'],config['gravity'])
    parts=[state['csm'],state['carrier']]
    bodies=[RigidBody(b['inertia_kg_m2'],b['body_to_inertial'],b['body_rate_rad_s']) for b in parts]
    pos=[b['position_m'][:] for b in parts]
    vel=[b['velocity_m_s'][:] for b in parts]
    lm=state['attached_lm']
    offset=rotate(inverse(bodies[1].attitude),[x-y for x,y in zip(lm['position_m'],pos[1])])
    steps=round(60/step_s)
    for i in range(steps+1):
        q=bodies[1].attitude
        lp=[a+b for a,b in zip(pos[1],rotate(q,offset))]
        lv=[a+b for a,b in zip(vel[1],rotate(q,cross(bodies[1].rate,offset)))]
        if i==0 and (math.dist(lv,lm['velocity_m_s'])>1e-8 or abs(math.dist(pos[0],lp)-state['spacing_m'])>1e-7):
            raise ValueError('Inconsistent attached LM state')
        yield dict(index=i,seconds=state['seconds']+i*step_s,positions=pos.copy()+[lp],
                   velocities=vel.copy()+[lv],attitudes=[b.attitude for b in bodies],
                   rates=[b.rate for b in bodies],center_distance_m=math.dist(pos[0],lp))
        if i==steps:
            break
        for j,b in enumerate(bodies):
            half=[v+.5*step_s*a for v,a in zip(vel[j],gravity.acceleration(pos[j]))]
            pos[j]=[x+step_s*v for x,v in zip(pos[j],half)]
            vel[j]=[v+.5*step_s*a for v,a in zip(half,gravity.acceleration(pos[j]))]
            b.step(step_s,[0.,0.,0.])
