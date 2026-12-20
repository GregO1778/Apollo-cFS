"""Explicit oblate reference surface, independent of gravity coefficients."""
import copy,math
from reference_frames import vector

class ReferenceSurface:
    def __init__(self,radius,config=None):
        if type(radius) not in (int,float) or not math.isfinite(radius) or radius<=0:raise ValueError('Positive surface radius required')
        self.a=radius;self.f=0.;self.axis=[0.,0.,1.];self.config=copy.deepcopy(config)
        if config is not None:
            keys={'semi_major_m','flattening','axis_inertial','provenance'}
            if not isinstance(config,dict) or set(config)!=keys:raise ValueError('Explicit ellipsoid surface required')
            self.a=config['semi_major_m'];self.f=config['flattening']
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in (self.a,self.f)) or self.a<=0 or not 0<=self.f<.5:raise ValueError('Invalid oblate surface parameters')
            self.axis=vector(config['axis_inertial'],3,'Surface symmetry axis')
            if abs(math.hypot(*self.axis)-1)>1e-12:raise ValueError('Unit surface symmetry axis required')
            if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Surface provenance required')
        self.b=self.a*(1-self.f)

    def normalized(self,value):
        p=vector(value,3,'Surface vector');z=sum(x*n for x,n in zip(p,self.axis))
        return [x/self.a+z*n*(1/self.b-1/self.a) for x,n in zip(p,self.axis)]

    def level(self,position):return math.hypot(*self.normalized(position))-1

    def project_radial(self,position):
        norm=math.hypot(*self.normalized(position))
        if norm==0:raise ValueError('Surface projection undefined at center')
        return [x/norm for x in position]

    def height(self,position):
        p=vector(position,3,'Surface position');z=sum(x*n for x,n in zip(p,self.axis))
        rho=math.hypot(*[x-z*n for x,n in zip(p,self.axis)])
        if not rho and not z:raise ValueError('Height undefined at center')
        if not self.f:return math.hypot(*p)-self.a
        e2=self.f*(2-self.f);lat=math.atan2(z,rho*(1-e2))
        for _ in range(100):
            n=self.a/math.sqrt(1-e2*math.sin(lat)**2)
            updated=math.atan2(z+e2*n*math.sin(lat),rho)
            if abs(updated-lat)<1e-14:lat=updated;break
            lat=updated
        else:raise ValueError('Surface height did not converge')
        return rho*math.cos(lat)+z*math.sin(lat)-self.a*math.sqrt(1-e2*math.sin(lat)**2)

    def snapshot(self):
        return dict(semi_major_m=self.a,flattening=self.f,axis_inertial=self.axis[:],configuration=copy.deepcopy(self.config))
