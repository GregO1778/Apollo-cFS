"""Analytic sloped plane compared with rotating triangular gear and radar fixtures."""
from itertools import product
from math import cos,sin,hypot,dist,isfinite
from terrain_surface import TerrainSurface
from landing_gear import LandingGear

def audit():
    radius=1737400.
    feet=[[-3,y,z] for y,z in ((2,2),(2,-2),(-2,-2),(-2,2))]
    cfg=dict(feet_body_m=feet,stiffness_n_m=50000,damping_n_s_m=5000,
        friction_coefficient=.8,friction_transition_m_s=.1,maximum_stroke_m=.8,
        surface_rotation_rad_s=[0,0,0],owner='retained',provenance='Synthetic LM parameter envelope')
    gear=LandingGear(cfg)
    errors=[0.]*4
    histogram=[0]*5
    peak=0.
    for a,b,h,w in product((-.08,0,.08),(-.05,0,.05),(-.03,.03),(-2.66e-6,0,2.66e-6)):
        vertices=[[radius+h+a*y+b*z,y,z] for y,z in ((-30,-30),(30,-30),(30,30),(-30,30))]
        surface=TerrainSurface(dict(vertices_m=vertices,triangles=[[0,1,2],[0,2,3]],
            reflectivity=[1.,1.],minimum_radar_reflectivity=.1,provenance='Synthetic tilted plane'),[0,0,w])
        length=hypot(1,a,b)
        for t,depth,rate in product((0,100,20000),(-.12,.015,.125,.38),(-.1,.1)):
            angle=t*w
            c,s=cos(angle),sin(angle)
            def rot(x,y,z):return [c*x-s*y,s*x+c*y,z]
            x=radius+3-depth
            out=gear.forces(rot(x,0,0),rot(-1,w*x,0),[cos(angle/2),0,0,sin(angle/2)],
                [0,0,w+rate],radius,.005,7047.5,surface,t)
            ray=surface.ray(rot(x,0,0),rot(-1,0,0),t)
            errors[0]=max(errors[0],abs(ray['distance_m']-(3-depth-h)))
            count=0
            for (_,y,z),actual in zip(feet,out['contacts']):
                pen=max(0,(depth+h+a*y+b*z)/length)
                # Rigid surface rotation at the projected point differs by
                # omega cross normal times clearance, perpendicular to normal.
                vn=(-1-rate*y+3*rate*a)/length
                load=(50000*pen-5000*vn) if pen else 0
                errors[1:]=[max(e,abs(actual[k]-v)) for e,k,v in zip(errors[1:],
                    ('penetration_m','normal_velocity_m_s','normal_force_n'),(pen,vn,load))]
                if bool(actual['normal_force_n'])!=bool(load):raise ValueError('Contact classification')
                count+=bool(load)
                peak=max(peak,pen)
            histogram[count]+=1
    if not all(isfinite(v) and v<lim for v,lim in zip(errors,(1e-7,1e-7,1e-9,.005))):
        raise ValueError(errors)
    return dict(cases=sum(histogram),contact_counts=histogram,max_penetration_m=peak,
        max_errors=dict(zip(('range_m','penetration_m','velocity_m_s','load_n'),errors)),
        flight_calibrated=False,scope='Instantaneous synthetic slopes, height offsets and rotation. No landing trajectory or surveyed elevations.')
