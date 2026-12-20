"""Conservative two-body split of the recorded lumped payload for sensitivity work."""
import math
from rigid_body import physical_inertia, parallel_axis, separate
from release_balance import audit as balance
from saturn_checkpoint_budget import audit


def split(record, relative_push_m_s):
    if type(relative_push_m_s) not in (int,float) or not math.isfinite(relative_push_m_s) or relative_push_m_s<0:
        raise ValueError('Nonnegative separation speed required')
    c,p=record['configuration'],record['plant']
    stage=p['propulsion']['stages']['SIVB']
    if not p['tower']['released'] or any(stage['commands']) or max(stage['fractions'])>=.01:
        raise ValueError('Requires tower release and engine shutdown')
    tower=p['tower']['configuration']['mass_kg']
    m=p['mass_properties']
    audit(c,dict(prop=p['propulsion'],cooling=p['iu_cooling'],tower=tower,m=m,t=p['seconds']))
    g=c['geometry']['payload']
    a=c['propulsion']['payload_kg']-tower-p['iu_cooling']['vented_kg']
    b=m['mass']-a
    if min(a,b)<=0:
        raise ValueError('Invalid separated mass')
    d=[(y-x)*m['mass']/b for x,y in zip(g['center_body_m'],m['center'])]
    reduced=a*b/m['mass']
    parallel=parallel_axis(reduced,d)
    ia=[[a*v for v in row] for row in g['inertia_per_kg_m2']]
    ib=[[v-ia[i][j]-parallel[i][j] for j,v in enumerate(row)] for i,row in enumerate(m['inertia'])]
    physical_inertia(ia)
    physical_inertia(ib)
    j=[-reduced*relative_push_m_s*x/math.hypot(*d) for x in d]
    mech=separate(a,b,ia,ib,d,[0.,0.,0.],j,p['position_m'],p['velocity_m_s'],
                  p['body']['body_to_inertial'],p['body']['body_rate_rad_s'])
    delta=math.dist(mech['angular_momentum_about_original_com_before'],p['body']['angular_momentum_inertial_kg_m2_s'])
    if delta>.01:
        raise ValueError('Source angular momentum mismatch')
    report=balance(dict(name='lumped payload',mechanics=mech))
    return dict(seconds=p['seconds'],push_m_s=relative_push_m_s,mechanics=mech,
                audit=report,angular_difference_nms=delta,
                limitations='Virtual partition only. No CSM transposition, docking or LM extraction.')
