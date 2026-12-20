"""Landed nominal stack with depleted DPS and full APS, in MIT station axes."""
from rigid_body import parallel_axis, physical_inertia
from lm_nominal_mass import NominalLmMass
from lm_control_data import mass_properties, descent_engine_configuration
from lunar_environment import LunarEnvironment


def difference():
    whole = mass_properties('descent', 0)
    upper = mass_properties('ascent', 1)
    m, u = whole['mass_kg'], upper['mass_kg']
    center = [(m*x-u*y)/(m-u) for x,y in zip(whole['com_station_m'], upper['com_station_m'])]
    offsets = [parallel_axis(mass, [a-b for a,b in zip(point,whole['com_station_m'])])
               for mass,point in ((u,upper['com_station_m']), (m-u,center))]
    inertia = physical_inertia([[whole['inertia_kg_m2'][i][j]-upper['inertia_kg_m2'][i][j]
                                 -sum(t[i][j] for t in offsets) for j in range(3)] for i in range(3)])
    return whole, upper, dict(mass_kg=m-u, center_body_m=center, inertia_kg_m2=inertia)


class StackMass(NominalLmMass):
    description = 'MIT nominal ascent and residual dry descent stage by tensor subtraction'

    def __init__(self, config, stage, dry):
        super().__init__(dict(source_dataset='mit-lm-1968',vehicle_stage='ascent'), None, dry)
        self.lower = difference()[2]
        if config != dict(source_dataset='mit-lm-1968',vehicle_stage='landed') or not stage or stage.fuel or abs(stage.mass-self.lower['mass_kg'])>1e-8:
            raise ValueError('Expected depleted nominal descent stage')

    def components(self, fuel, rcs_fuel, stage_fuel):
        return self.assembly(fuel,rcs_fuel,stage_fuel,False), self.lower['inertia_kg_m2']

    def state(self, fuel, rcs_fuel, stage_fuel, attached):
        state = super().state(fuel,rcs_fuel,stage_fuel,False)
        if not attached:
            return state
        parts = (state['retained'], self.lower)
        m = sum(p['mass_kg'] for p in parts)
        center = [sum(p['mass_kg']*p['center_body_m'][i] for p in parts)/m for i in range(3)]
        tensors = [parallel_axis(p['mass_kg'],[a-b for a,b in zip(p['center_body_m'],center)]) for p in parts]
        tensors.extend(p['inertia_kg_m2'] for p in parts)
        inertia = physical_inertia([[sum(t[i][j] for t in tensors) for j in range(3)] for i in range(3)])
        state.update(mass_kg=m,center_body_m=center,inertia_kg_m2=inertia,released=self.lower.copy(),attached=True)
        return state


def landed(config, epoch):
    whole, upper, lower = difference()
    config.pop('initial_propulsion')
    delta = [a-b for a,b in zip(upper['com_station_m'],whole['com_station_m'])]
    for point in [config['rigid_body']['thrust_lever_body_m'],*config['instrument_locations'].values()]:
        if isinstance(point,list):
            point[:] = [x+y for x,y in zip(point,delta)]
    from lm_control_data import timed_rcs_configuration
    config['rcs'] = timed_rcs_configuration(whole['com_station_m'], False)
    config['rigid_body']['inertia_kg_m2'] = whole['inertia_kg_m2']
    config['mass_properties']['vehicle_stage']='landed'
    config['landing_gear'].update(owner='attached_stage',provenance='Estimated symmetric landed support on dry descent stage')
    config['ascent_engine']['command_acquisition']='maintained_on'
    config.update(initial_state_basis='Estimated landed stack with depleted DPS, symmetric support and zero release impulse',
        descent_engine=descent_engine_configuration(),
        attached_stage=dict(name='Dry descent stage', dry_mass_kg=lower['mass_kg'],fuel_kg=0,
            carries_landing_radar=True,carries_descent_engine=True,separation_impulse_body_n_s=[0,0,0],
            rigid_separation=dict(retained_inertia_kg_m2=upper['inertia_kg_m2'], released_inertia_kg_m2=lower['inertia_kg_m2'],
                com_separation_body_m=[a-b for a,b in zip(lower['center_body_m'],upper['com_station_m'])],
                application_point_body_m=[0,0,0],provenance=StackMass.description)),
        staging_sequence=dict(channels={k:dict(powered=True,k3_delay_s=.0175,k4_delay_s=.0175) for k in 'AB'},
            provenance='Midpoint relay delays, simulated STAGE switch at first P12 ON'))
    if config['main_engine_control']=='selected':
        config['descent_engine']['manual_throttle_fraction']=0.5  # depleted DPS
    model = LandedStack(config)
    model.elapsed = epoch
    model.staging_sequence.advance(epoch)
    model.launch_enabled = False
    return model


class LandedStack(LunarEnvironment):
    def step(self,dt,ags_discretes,lm_state=None):
        if self.launch_enabled and not self.separated and not self.staging_sequence.deadfaced and lm_state['channel11'] & 0o30000 == 0o10000:
            self.prelaunch = dict(seconds=self.elapsed,gear=self.landing_gear.snapshot(),mass=self.mass_geometry['mass_kg'])
            self.staging_command(True,True,False,False)
        return super().step(dt,ags_discretes,lm_state)
