"""Estimated finite-water IU evaporative cooling interface.

AS512 IU/145 opens and IU/105 closes the water valve. Heat capacity,
heat load, operating limits and valve faults are explicit engineering estimates.
Vapor leaves with vehicle velocity; zero resultant vent thrust is assumed.
"""
import copy,math
COMMANDS={0o145:True,0o105:False}
# AS512 M.DP25 AND =O006 assembles as 006000000 (left-justified).
# The engine removes the listing's unused low bit: mask 003000000,
# hence zero-based physical PIO053 bits 18 and 19, not bits 0 and 1.
THERMOSTAT_BITS=(18,19)
class IuCooling:
    def __init__(self,c):
        numeric={'water_kg','latent_heat_j_kg','capacity_j_k','load_w','maximum_cooling_w','setpoint_c','initial_temperature_c','maximum_temperature_c'}
        flags={'powered','failed_open','failed_closed'}
        if not isinstance(c,dict) or set(c)-{'thermostats'}!=numeric|flags|{'provenance'}:raise ValueError('Complete IU cooling definition required')
        for k in numeric:
            v=c[k]
            if type(v) not in (int,float) or not math.isfinite(v) or k in ('water_kg','latent_heat_j_kg','capacity_j_k','load_w','maximum_cooling_w') and v<=0:raise ValueError('Finite thermal parameters required')
        if any(type(c[k]) is not bool for k in flags) or c['failed_open'] and c['failed_closed']:raise ValueError('Explicit nonconflicting valve faults required')
        if not c['setpoint_c']<=c['initial_temperature_c']<c['maximum_temperature_c'] or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Ordered operating limits and provenance required')
        t=c.get('thermostats')
        if t is not None:
            if not isinstance(t,dict) or set(t)!={'on_c','off_c','faults','provenance'}:raise ValueError('Complete redundant cooling thermostats required')
            if any(type(t[k]) not in (int,float) or not math.isfinite(t[k]) for k in ('on_c','off_c')) or not c['setpoint_c']<=t['off_c']<t['on_c']<c['maximum_temperature_c']:raise ValueError('Ordered thermostat thresholds required')
            if not isinstance(t['faults'],list) or len(t['faults'])!=2 or any(f not in ('healthy','open','closed') for f in t['faults']) or not isinstance(t['provenance'],str) or not t['provenance'].strip():raise ValueError('Two known thermostat states and provenance required')
        self.thermostats=[False,False];self.delivered=[None,None]
        self.config=copy.deepcopy(c);self.seconds=0.;self.commanded=False;self.water=c['water_kg'];self.vented=0.;self.temperature=c['initial_temperature_c'];self.input_j=0.;self.removed_j=0.;self.tripped=False;self.events=[]
    @property
    def open(self):return self.config['failed_open'] or (self.config['powered'] and self.commanded and not self.config['failed_closed'])
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact IU cooling selector epoch required')
        self.commanded=COMMANDS[address] if self.config['powered'] else False
        self.events.append(dict(seconds=seconds,address=address,valve_open=self.open));return True
    def advance(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone 20 ms cooling boundary required')
        dt=seconds-self.seconds;c=self.config;heat=c['load_w']*dt
        demand=max(0.,(self.temperature-c['setpoint_c'])*c['capacity_j_k']+heat)
        removed=min(demand,c['maximum_cooling_w']*dt,self.water*c['latent_heat_j_kg']) if self.open else 0.
        mass=removed/c['latent_heat_j_kg'];self.water=max(0.,self.water-mass);self.vented+=mass;self.input_j+=heat;self.removed_j+=removed
        self.temperature+=(heat-removed)/c['capacity_j_k'];self.seconds=seconds
        if self.temperature>=c['maximum_temperature_c'] and not self.tripped:self.tripped=True;self.events.append(dict(seconds=seconds,event='IU_thermal_operating_limit'))
        if 'thermostats' in c:
            t=c['thermostats']
            for i,fault in enumerate(t['faults']):
                if not c['powered'] or fault=='open':self.thermostats[i]=False
                elif fault=='closed':self.thermostats[i]=True
                elif self.temperature>=t['on_c']:self.thermostats[i]=True
                elif self.temperature<=t['off_c']:self.thermostats[i]=False
        return mass
    def drain_inputs(self):
        rows=[]
        if 'thermostats' in self.config:
            for i,value in enumerate(self.thermostats):
                level=int(value)
                if self.delivered[i]!=level:
                    rows.append(dict(command='input_bit',port=0o53,bit=THERMOSTAT_BITS[i],level=level,seconds=self.seconds,source='IU cooling thermostat '+str(i+1)))
                    self.delivered[i]=level
        return rows
    def snapshot(self):return dict(**({'thermostats':self.thermostats[:],'delivered_thermostats':self.delivered[:]} if 'thermostats' in self.config else {}),seconds=self.seconds,valve_command=self.commanded,valve_open=self.open,water_kg=self.water,vented_kg=self.vented,temperature_c=self.temperature,input_j=self.input_j,removed_j=self.removed_j,tripped=self.tripped,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():return dict(water_kg=.2,latent_heat_j_kg=2260000.,capacity_j_k=6000.,load_w=100.,maximum_cooling_w=200.,setpoint_c=20.,initial_temperature_c=20.,maximum_temperature_c=60.,powered=True,failed_open=False,failed_closed=False,provenance='AS512 IU water-valve commands; explicit synthetic finite-water thermal estimates, zero resultant vent thrust and water included in payload mass; not IU flight calibration')
