"""Mass and momentum accounting for an explicitly configured attached stage."""
import math
import copy
from gravity_field import GravityField
from ephemeris_gravity import EphemerisGravity,at as gravity_at
from reference_surface import ReferenceSurface
from rigid_body import RigidBody,tensor,assembly_inertia,physical_inertia
from reference_frames import vector,rotate


def _unit_interval_roots(coefficients):
    """Isolate polynomial roots on monotone intervals, including tangencies."""
    c=list(coefficients)
    while len(c)>1 and c[-1]==0:c.pop()
    if len(c)==1:return []
    def value(x):
        y=0.
        for a in reversed(c):y=y*x+a
        return y
    critical=_unit_interval_roots([i*c[i] for i in range(1,len(c))])
    points=sorted(set([0.,1.]+critical));roots=[]
    for x in points:
        tolerance=32*math.ulp(1.)*max(1.,sum(abs(a)*abs(x)**i for i,a in enumerate(c)))
        if abs(value(x))<=tolerance:roots.append(x)
    for low,high in zip(points,points[1:]):
        a,b=value(low),value(high)
        if a*b>=0:continue
        for _ in range(60):
            mid=(low+high)/2;v=value(mid)
            if v==0:low=high=mid;break
            if (a<0)==(v<0):low=mid;a=v
            else:high=mid
        roots.append((low+high)/2)
    return sorted(set(roots))


def _surface_time(position,velocity,acceleration,dt,radius):
    # The existing Verlet position path is quadratic within a slice. Its
    # squared distance is quartic; endpoint-only detection misses fly-throughs.
    p=[x/radius for x in position];v=[x*dt/radius for x in velocity]
    h=[.5*x*dt*dt/radius for x in acceleration]
    dot=lambda a,b:sum(x*y for x,y in zip(a,b))
    distance=math.hypot(*position)
    c=[((distance-radius)/radius)*((distance+radius)/radius),
       2*dot(p,v),dot(v,v)+2*dot(p,h),2*dot(v,h),dot(h,h)]
    if not all(math.isfinite(x) for x in c):raise ValueError('Non-finite released-stage contact trajectory')
    roots=_unit_interval_roots(c)
    return dt*roots[0] if roots else None


class ReleasedStage:
    """Unpowered point mass with explicit gravity and a shared reference surface."""
    def __init__(self,name,mass,position,velocity,seconds,mu,radius,rigid=None,gravity=None,surface=None):
        self.gravity=copy.deepcopy(gravity) if gravity is not None else GravityField(mu,radius)
        if self.gravity.mu!=mu or self.gravity.radius!=radius:raise ValueError("Released body gravity constants differ")
        self.surface=copy.deepcopy(surface) if surface is not None else ReferenceSurface(radius)
        self.name=name;self.mass=mass
        self.rigid=copy.deepcopy(rigid)
        self.position=vector(position,3,'Released position')
        self.velocity=vector(velocity,3,'Released velocity')
        for value in (mass,mu,radius):
            if type(value) not in (int,float) or not math.isfinite(value) or value<=0:
                raise ValueError('Positive finite released-body parameters required')
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<0:
            raise ValueError('Finite nonnegative separation time required')
        self.seconds=seconds;self.mu=mu;self.radius=radius;self.steps=0
        self.impact=None
        if self.surface.level(self.position)<=0:
            raise ValueError('Released stage starts at or below the reference surface')
    def step(self,dt,force_body_n=None,torque_body_nm=None):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:
            raise ValueError('Released-body slice must be at most 20 ms')
        if self.impact is not None:return
        external=[0.,0.,0.]
        torque_external=[0.,0.,0.]
        if force_body_n is not None or torque_body_nm is not None:
            if self.rigid is None:raise ValueError('Powered released body requires physical attitude')
            self.powered_history=True
            external=[x/self.mass for x in rotate(self.rigid.attitude,vector(force_body_n,3,'Released-body force'))]
            torque_external=vector(torque_body_nm,3,'Released-body torque')
        a=[x+y for x,y in zip(gravity_at(self.gravity,self.seconds).acceleration(self.position),external)]
        contact=(_surface_time(self.surface.normalized(self.position),self.surface.normalized(self.velocity),self.surface.normalized(a),dt,1.) if self.surface.f else _surface_time(self.position,self.velocity,a,dt,self.surface.a))
        elapsed=dt if contact is None else contact
        p=[self.position[i]+self.velocity[i]*elapsed+.5*a[i]*elapsed*elapsed for i in range(3)]
        if contact is not None:
            p=self.surface.project_radial(p)
        b=[x+y for x,y in zip(gravity_at(self.gravity,self.seconds+elapsed).acceleration(p),external)]
        v=[self.velocity[i]+.5*(a[i]+b[i])*elapsed for i in range(3)]
        rotation=copy.deepcopy(self.rigid)
        if rotation and elapsed:
            from reference_frames import advance
            midpoint=[p+v*elapsed/2 for p,v in zip(self.position,self.velocity)]
            torque=gravity_at(self.gravity,self.seconds+elapsed/2).torque(midpoint,advance(rotation.attitude,rotation.rate,elapsed/2),rotation.inertia)
            rotation.step(elapsed,[x+y for x,y in zip(torque,torque_external)])
        event=None
        if contact is not None:
            event=dict(seconds=self.seconds+elapsed,position_m=p[:],preimpact_velocity_m_s=v[:],
                       speed_m_s=math.hypot(*v),translational_kinetic_energy_j=.5*self.mass*sum(x*x for x in v),
                       rigid_body_before_impact=rotation.snapshot() if rotation else None,
                       model='terminal COM contact with explicit reference surface',
                       postimpact_motion_modeled=False)
        self.position=p;self.velocity=v;self.seconds+=elapsed;self.steps+=1;self.rigid=rotation;self.impact=event
    def snapshot(self):
        return dict(**({'gravity':self.gravity.snapshot()} if self.gravity.config is not None or isinstance(self.gravity,EphemerisGravity) else {}),name=self.name,mass_kg=self.mass,seconds=self.seconds,
                    position_m=self.position[:],velocity_m_s=self.velocity[:],
                    altitude_m=self.surface.height(self.position),surface=self.surface.snapshot(),
                    integration_steps=self.steps,model='externally powered rigid released body' if getattr(self,'powered_history',False) else 'unpowered configured-gravity point mass' if self.gravity.config is not None or isinstance(self.gravity,EphemerisGravity) else 'unpowered spherical-gravity point mass',
                    impact_dynamics_modeled=False,flight_calibration_verified=False,
                    **({'terminal':True,'termination_reason':'surface contact','impact':copy.deepcopy(self.impact)} if self.impact is not None else {}),
                    rigid_body=self.rigid.snapshot() if self.rigid else None)

class AttachedStage:
    def __init__(self,config):
        required={'name','dry_mass_kg','fuel_kg','separation_impulse_body_n_s','carries_landing_radar'}
        if not isinstance(config,dict) or set(config)-required-{'rigid_separation','carries_descent_engine'} or required-set(config):raise ValueError('Complete attached-stage definition required')
        if not isinstance(config['name'],str) or not config['name'].strip():raise ValueError('Stage name required')
        for key in ('dry_mass_kg','fuel_kg'):
            value=config[key]
            if type(value) not in (int,float) or not math.isfinite(value) or value<0:raise ValueError('Invalid stage mass')
        self.mass=config['dry_mass_kg']+config['fuel_kg']
        self.fuel=float(config['fuel_kg'])
        self.carries_descent_engine=config.get('carries_descent_engine',False)
        if type(self.carries_descent_engine) is not bool:raise ValueError('Descent-engine attachment must be boolean')
        if not 0<self.mass<=20000 or config['dry_mass_kg']<=0:raise ValueError('Stage mass outside model range')
        if type(config['carries_landing_radar'])!=bool:raise ValueError('Radar attachment must be explicit')
        self.rigid_separation=config.get('rigid_separation')
        if self.rigid_separation is not None:
            c=self.rigid_separation
            if not isinstance(c,dict) or set(c)!={'retained_inertia_kg_m2','released_inertia_kg_m2','com_separation_body_m','application_point_body_m','provenance'}:raise ValueError('Complete rigid separation geometry required')
            physical_inertia(c['retained_inertia_kg_m2']);physical_inertia(c['released_inertia_kg_m2'])
            tensor(c['retained_inertia_kg_m2']);tensor(c['released_inertia_kg_m2'])
            vector(c['com_separation_body_m'],3,'COM separation');vector(c['application_point_body_m'],3,'Impulse point')
            if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Separation provenance required')
        self.config=copy.deepcopy(config)
        self.rigid_separation=copy.deepcopy(self.rigid_separation)
        self.impulse=vector(config['separation_impulse_body_n_s'],3,'Separation impulse')
        if math.sqrt(sum(x*x for x in self.impulse))>100000:raise ValueError('Separation impulse outside bench range')
        self.released=False

    def consume(self,burned):
        if self.released or type(burned) not in (int,float) or not math.isfinite(burned) or not 0<=burned<=self.fuel:raise ValueError('Invalid attached-stage propellant consumption')
        self.fuel-=burned;self.mass=self.config['dry_mass_kg']+self.fuel

    def release(self,retained_mass,position,velocity,attitude,seconds):
        if self.released:raise ValueError('Stage already released')
        if not math.isfinite(retained_mass) or retained_mass<=0:raise ValueError('Positive retained mass required')
        impulse=rotate(attitude,self.impulse)
        retained_velocity=[velocity[i]+impulse[i]/retained_mass for i in range(3)]
        released_velocity=[velocity[i]-impulse[i]/self.mass for i in range(3)]
        event={'seconds':seconds,'name':self.config['name'],'released_mass_kg':self.mass,
            'released_dry_mass_kg':self.config['dry_mass_kg'],'released_fuel_kg':self.fuel,
            'retained_mass_kg':retained_mass,'impulse_inertial_n_s':impulse,
            'position_m':list(position),'velocity_before_m_s':list(velocity),
            'retained_velocity_m_s':retained_velocity,'released_velocity_m_s':released_velocity,
            'landing_radar_detached':self.config['carries_landing_radar'],
            'released_body_propagated':False}
        self.released=True
        return retained_velocity,event
