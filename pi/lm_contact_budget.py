"""Independent power balance and compression bounds for the LM gear bench."""
from itertools import product
import math
from landing_gear import LandingGear

class Plane:
    def contact(self,p,t):
        return dict(clearance_m=p[0]-1737400,normal=[1.,0.,0.],velocity_m_s=[0.,0.,0.])

def compression_bound(mass,speed,stiffness,g=4.9028e12/1737400**2):
    """Four equally compressed feet. Drop all damping to bound first compression."""
    if not all(math.isfinite(q) and q>0 for q in (mass,stiffness,g)) or not 0<=speed<math.inf:
        raise ValueError("Invalid contact envelope")
    # 2 k x^2 <= m g x + m v^2 / 2
    return (mass*g+math.sqrt((mass*g)**2+4*stiffness*mass*speed**2))/(4*stiffness)

def audit():
    plane=Plane()
    power_error=0.
    load_error=0.
    counts=[0]*5
    for k,c,mu,tilt,depth,speed,slide,omega in product(
        (45000,55000),(4500,5500),(.72,.88),(-.12,0,.12),
        (.03,.18,.35),(-2.,-.5,.5,2.),(-.6,.04,.6),(-.18,.18)):
        cfg=dict(feet_body_m=[[-3,y,z] for y,z in ((2,2),(2,-2),(-2,-2),(-2,2))],
                 stiffness_n_m=k,damping_n_s_m=c,friction_coefficient=mu,
                 friction_transition_m_s=.1,maximum_stroke_m=.8,surface_rotation_rad_s=[0,0,0],
                 owner='retained',provenance='Estimated descent bench with ten percent parameter variation')
        model=LandingGear(cfg)
        cs,sn=math.cos(tilt),math.sin(tilt)
        vx,vy=-speed,slide
        out=model.forces([1737403-depth,0,0],[vx,vy,0],
                         [math.cos(tilt/2),0,0,math.sin(tilt/2)],[0,0,omega],
                         1737400,.005,7047.5,plane)
        fx,fy,_=out['force_body_n']
        power=fx*(cs*vx+sn*vy)+fy*(-sn*vx+cs*vy)+omega*out['torque_body_nm'][2]
        total=loss=0.
        active=0
        for y in (-2,2):
            armx,army=-3*cs-y*sn,-3*sn+y*cs
            x=depth-3-armx
            if x<=0:continue
            normal=vx-omega*army
            lateral=abs(vy+omega*armx)
            load=max(0,k*x-c*normal)
            total+=2*load
            active+=2*int(load>0)
            loss+=2*((k*x-load)*normal+mu*load*lateral*min(1,lateral/.1))
            power-=2*k*x*normal
        counts[active]+=1
        load_error=max(load_error,abs(total-(cs*fx-sn*fy)))
        power_error=max(power_error,abs(power+loss))
        if not math.isfinite(power) or power>1.e-4 or loss<0 or power_error>1.e-4 or load_error>1.e-4:
            raise ValueError("Gear work or normal load does not balance")
    stroke=compression_bound(15025.3,2.,45000)
    return dict(cases=sum(counts),active_feet_histogram=counts,maximum_power_error_w=power_error,
                maximum_load_error_n=load_error,symmetric_compression_limit_m=stroke,
                symmetric_margin_m=.8-stroke,flight_calibrated=False,
                scope="Estimated flat contact. Stroke bound only for equal vertical compression up to 2 m/s. No crush or terrain qualification.")
