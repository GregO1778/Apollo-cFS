"""Bounded upright, calm-water translation estimate initialized at first contact.

Local vertical heave only. No slamming/added mass, waves, roll, flooding,
parachute loads or crew-load qualification. Never overwrites preimpact evidence.
"""
import copy,math


def estimated_configuration():
    return dict(water_density_kg_m3=1025.,waterplane_area_m2=10.,effective_height_m=2.,
        vertical_drag_coefficient=1.,gravity_m_s2=9.80665,max_depth_m=5.,
        provenance='Upright prismatic displacement and drag engineering estimate; not Apollo hydrodynamic calibration')

class WaterResponse:
    def __init__(self,contact,config):
        if not isinstance(config,dict) or set(config)!=set(estimated_configuration()):raise ValueError('Complete water-response estimate required')
        for k,v in config.items():
            if k!='provenance' and (type(v) not in (int,float) or not math.isfinite(v) or v<=0):raise ValueError('Positive finite water coefficient required')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Water-response provenance required')
        if not isinstance(contact,dict) or contact.get('state_is_preimpact') is not True:raise ValueError('Recorded preimpact contact required')
        for k in ('mass_kg','downward_speed_m_s','seconds'):
            if type(contact.get(k)) not in (int,float) or not math.isfinite(contact[k]) or contact[k]<0:raise ValueError('Finite contact mass, downward speed and epoch required')
        if contact['mass_kg']<=0:raise ValueError('Positive contact mass required')
        self.config=copy.deepcopy(config);self.contact=copy.deepcopy(contact);self.mass=contact['mass_kg']
        if self.mass>=config['water_density_kg_m3']*config['waterplane_area_m2']*config['effective_height_m']:raise ValueError('Insufficient modeled buoyancy for floating equilibrium')
        self.seconds=0.;self.height=0.;self.velocity=-contact['downward_speed_m_s'];self.dissipated=0.;self.peak_depth=0.;self.peak_support=0.
        self.initial_energy=self.energy()
    def loads(self,z,v):
        c=self.config;depth=max(0.,-z);wet=min(depth,c['effective_height_m'])
        buoyancy=c['water_density_kg_m3']*c['gravity_m_s2']*c['waterplane_area_m2']*wet
        drag=-.5*c['water_density_kg_m3']*c['vertical_drag_coefficient']*c['waterplane_area_m2']*min(1.,wet/c['effective_height_m'])*abs(v)*v
        return buoyancy,drag
    def energy(self):
        c=self.config;d=max(0.,-self.height);h=c['effective_height_m']
        integral=.5*d*d if d<=h else h*d-.5*h*h
        return .5*self.mass*self.velocity**2+self.mass*c['gravity_m_s2']*self.height+c['water_density_kg_m3']*c['gravity_m_s2']*c['waterplane_area_m2']*integral
    def advance(self,dt, *, integration_step=.00025):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Water slice must be at most 20 ms')
        if type(integration_step) not in (int,float) or not math.isfinite(integration_step) or not 0<integration_step<=.00025:raise ValueError('Water integration step must be within (0,0.00025] seconds')
        p=copy.copy(self);n=math.ceil(dt/integration_step);h=dt/n
        def derivative(y):
            b,d=p.loads(y[0],y[1]);return [y[1],(b+d)/p.mass-p.config['gravity_m_s2'],-d*y[1]]
        for _ in range(n):
            y=[p.height,p.velocity,p.dissipated];k1=derivative(y)
            k2=derivative([a+h*b/2 for a,b in zip(y,k1)]);k3=derivative([a+h*b/2 for a,b in zip(y,k2)]);k4=derivative([a+h*b for a,b in zip(y,k3)])
            p.height,p.velocity,p.dissipated=[a+h*(b+2*c+2*d+e)/6 for a,b,c,d,e in zip(y,k1,k2,k3,k4)]
            if not all(math.isfinite(x) for x in (p.height,p.velocity,p.dissipated)) or -p.height>p.config['max_depth_m']:raise ValueError('Water response exceeds declared model envelope')
            p.peak_depth=max(p.peak_depth,-p.height);b,d=p.loads(p.height,p.velocity);p.peak_support=max(p.peak_support,abs((b+d)/p.mass))
        p.seconds+=dt;self.__dict__.update(p.__dict__)
    def snapshot(self):
        c=self.config
        return dict(seconds_after_contact=self.seconds,height_relative_surface_m=self.height,vertical_velocity_m_s=self.velocity,
            equilibrium_draft_m=self.mass/(c['water_density_kg_m3']*c['waterplane_area_m2']),peak_depth_m=self.peak_depth,
            peak_modeled_support_acceleration_m_s2=self.peak_support,dissipated_energy_j=self.dissipated,
            energy_balance_residual_j=self.energy()+self.dissipated-self.initial_energy,
            configuration=copy.deepcopy(c),preimpact_contact=copy.deepcopy(self.contact),
            model='Independent upright calm-water heave estimate; no six-degree-of-freedom continuation',
            historical_splashdown_validated=False,crew_loads_qualified=False)
