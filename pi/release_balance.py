"""Independent two-body release check, SI, common inertial axes."""
import math

def cross(a,b):
    return [a[i-2]*b[i-1]-b[i-2]*a[i-1] for i in range(3)]

def spin(b):
    w=b['body_rate_rad_s']
    h=[math.fsum(a*x for a,x in zip(row,w)) for row in b['inertia_kg_m2']]
    q,*u=b['body_to_inertial']
    if abs(math.hypot(q,*u)-1)>1e-10:raise ValueError('Bad attitude')
    a=cross(u,h)
    return [x+2*(q*y+z) for x,y,z in zip(h,a,cross(u,a))]

def audit(item):
    m=item['mechanics']
    a,b=m['retained'],m['released']
    x,y=a['mass_kg'],b['mass_kg']
    if min(x,y)<=0 or any(m['external_impulse_n_s']):raise ValueError('Expected isolated separation')
    va,vb=a['velocity_m_s'],b['velocity_m_s']
    dr=[l-r for l,r in zip(a['position_m'],b['position_m'])]
    dv=[l-r for l,r in zip(va,vb)]
    mu=x*y/(x+y)
    orbital=cross(dr,dv)
    p=[x*l+y*r for l,r in zip(va,vb)]
    h=[l+r+mu*o for l,r,o in zip(spin(a),spin(b),orbital)]
    pe=math.dist(p,m['linear_momentum_before'])
    he=math.dist(h,m['angular_momentum_about_original_com_before'])
    if not (pe<.001 and he<.01):raise ValueError((item['name'],pe,he))
    # Independent unit perturbations. Keep the two recorded states fixed.
    return dict(name=item['name'],linear_error_ns=pe,angular_error_nms=he,
        relative_speed_m_s=math.hypot(*dv),relative_energy_j=.5*mu*math.hypot(*dv)**2,
        sensitivity_per_mm_nms=.001*mu*math.hypot(*dv),
        sensitivity_per_mm_s_nms=.001*mu*math.hypot(*dr))
