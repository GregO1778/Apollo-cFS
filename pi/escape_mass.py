"""Open-system mass properties in the axes of the wet CM/tower assembly.

Removed material carries its local co-rotation momentum away. Do not also
accelerate the remaining body by imposing constant angular momentum on it.
Intrinsic moments use uniform equivalent cylinders along +X.
"""
from math import isfinite
from rigid_body import parallel_axis, physical_inertia, tensor, cross
from reference_frames import vector


def coupled(configuration):
    import copy
    c=copy.deepcopy(configuration)
    c['grain_model']=dict(main_radius_m=.30,main_length_m=3.,
                         pitch_radius_m=.10,pitch_length_m=.25,
                         provenance='Equivalent grain dimensions estimated. Main centered on wet tower, pitch centered at installation. Motor lines fixed in wet axes.')
    if 'motor_installation' in c:
        c['motor_installation']['provenance']+=' Coupled variant holds this line fixed at release.'
    return c


class BurnGeometry:
    def __init__(self,c,body):
        self.mass=body.mass
        self.wet=physical_inertia(body.rigid.inertia)
        self.cm=c['cm_mass_kg']
        self.tower=self.mass-self.cm
        self.sep=vector(c['tower_jettison']['separation_body_m'],3,'Wet separation')
        self.origin=vector(c['tower_jettison']['application_point_body_m'],3,'Wet joint')
        g=c['grain_model']
        self.grains=[]
        for key,arm in [('main',[x*self.cm/self.mass for x in self.sep]),
                        ('pitch',c.get('pitch_motor',{}).get('lever_body_m',[0.,0.,0.]))]:
            r,l=g[key+'_radius_m'],g[key+'_length_m']
            if any(type(v) not in (float,int) or not isfinite(v) or v<=0 for v in (r,l)):
                raise ValueError('Invalid equivalent grain')
            unit=parallel_axis(1.,arm)
            unit[0][0]+=r*r/2
            for i in (1,2):unit[i][i]+=(3*r*r+l*l)/12
            self.grains.append((arm,unit))
        main=c['motor_fuel_kg']
        pitch=c.get('pitch_motor',{}).get('fuel_kg',0.)
        self.capacity=(main,pitch)
        self.cm_tensor=c['tower_jettison']['cm_inertia_kg_m2']
        for a,b in [(0,0),(main,0),(0,pitch),(main,pitch)]:
            self.state(a,b)

    def state(self,main,pitch):
        spent=(main,pitch)
        if any(not 0<=m<=cap+1e-8 for m,cap in zip(spent,self.capacity)):
            raise ValueError('Invalid depletion')
        mass=self.mass-main-pitch
        if mass<=self.cm:raise ValueError('Dry tower exhausted')
        shift=[-sum(m*g[0][i] for m,g in zip(spent,self.grains))/mass for i in range(3)]
        axis=parallel_axis(mass,shift)
        inertia=[[self.wet[i][j]-axis[i][j]-sum(m*g[1][i][j] for m,g in zip(spent,self.grains))
                  for j in range(3)] for i in range(3)]
        sep=[(self.tower/self.mass*x+y)*mass/(mass-self.cm) for x,y in zip(self.sep,shift)]
        joint=[x-y for x,y in zip(self.origin,shift)]
        orbital=parallel_axis(self.cm*(mass-self.cm)/mass,sep)
        physical_inertia([[inertia[i][j]-orbital[i][j]-self.cm_tensor[i][j] for j in range(3)] for i in range(3)])
        return mass,shift,physical_inertia(inertia),sep,joint

    @staticmethod
    def torque(wet_torque,shift,propulsion):
        return [x-y for x,y in zip(wet_torque,cross(shift,propulsion))]
