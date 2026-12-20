"""Finite, isothermal S-IVB LOX pressurant interface (engineering estimate).

AS-512 selectors 152/172 close/open the pressurization shutoff; 171/167
select flight pressurization. Gas mass stays aboard and is included in stage
dry mass. No vent loss, boiling or heat-exchanger calibration is claimed.
"""
import copy,math
COMMANDS={0o152:('shutoff_open',False),0o172:('shutoff_open',True),0o171:('flight_pressure',True),0o167:('flight_pressure',False)}

class SivbLoxPressure:
    def __init__(self,c):
        numeric={'initial_ullage_m3','initial_oxidizer_kg','liquid_density_kg_m3','temperature_k','gas_constant_j_kg_k','initial_tank_gas_kg','initial_bottle_gas_kg','maximum_flow_kg_s','regulator_pa','minimum_feed_pa'}
        if not isinstance(c,dict) or set(c)!=numeric|{'powered','failed_shutoff','provenance'}:raise ValueError('Complete finite LOX pressurant definition required')
        for key in numeric:
            x=c[key]
            if type(x) not in (int,float) or not math.isfinite(x) or x<=0:raise ValueError('Positive finite pressure parameter required: '+key)
        if c['minimum_feed_pa']>=c['regulator_pa']:raise ValueError('Regulator must exceed minimum feed pressure')
        if any(type(c[k]) is not bool for k in ('powered','failed_shutoff')):raise ValueError('Explicit pressure supply/failure required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Pressure estimate provenance required')
        rt=c['gas_constant_j_kg_k']*c['temperature_k']
        volume=c['initial_ullage_m3']+c['initial_oxidizer_kg']/c['liquid_density_kg_m3']
        if not all(math.isfinite(x) and x>0 for x in (rt,volume,c['initial_tank_gas_kg']*rt/c['initial_ullage_m3'],c['regulator_pa']*volume/rt,c['initial_tank_gas_kg']+c['initial_bottle_gas_kg'])):raise ValueError('Pressure parameters overflow or underflow')
        self.config=copy.deepcopy(c);self.seconds=0.;self.tank=c['initial_tank_gas_kg'];self.bottle=c['initial_bottle_gas_kg']
        self.temperature=c['temperature_k'];self.volume=c['initial_ullage_m3'];self.oxidizer=c['initial_oxidizer_kg'];self.shutoff_open=False;self.flight_pressure=False;self.events=[]
    @property
    def pressure(self):return self.tank*self.config['gas_constant_j_kg_k']*self.temperature/self.volume
    @property
    def feed_available(self):return self.pressure>=self.config['minimum_feed_pa']
    def command(self,address,seconds):
        if address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Pressure contact requires current boundary')
        name,value=COMMANDS[address];setattr(self,name,value);self.events.append(dict(seconds=seconds,address=address,contact=name,level=value));return True
    def advance(self,seconds,oxidizer,inlet_temperature_k=None):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Pressure requires monotone 20 ms slices')
        if type(oxidizer) not in (int,float) or not math.isfinite(oxidizer) or not 0<=oxidizer<=self.oxidizer+1e-9:raise ValueError('Monotone nonnegative LOX inventory required')
        if inlet_temperature_k is not None and (type(inlet_temperature_k) not in (int,float) or not math.isfinite(inlet_temperature_k) or inlet_temperature_k<=0):raise ValueError('Positive inlet temperature required')
        c=self.config;dt=seconds-self.seconds
        inlet=c['temperature_k'] if inlet_temperature_k is None else inlet_temperature_k
        volume=c['initial_ullage_m3']+(c['initial_oxidizer_kg']-oxidizer)/c['liquid_density_kg_m3']
        target=max(0.,(c['regulator_pa']*volume/c['gas_constant_j_kg_k']-self.tank*self.temperature)/inlet)
        moved=min(self.bottle,c['maximum_flow_kg_s']*dt,target) if self.shutoff_open and self.flight_pressure and c['powered'] and not c['failed_shutoff'] else 0.
        self.temperature=(self.tank*self.temperature+moved*inlet)/(self.tank+moved)
        self.tank+=moved;self.bottle-=moved;self.volume=volume;self.oxidizer=oxidizer;self.seconds=seconds
    def snapshot(self):
        return dict(seconds=self.seconds,pressure_pa=self.pressure,temperature_k=self.temperature,feed_available=self.feed_available,tank_gas_kg=self.tank,bottle_gas_kg=self.bottle,ullage_volume_m3=self.volume,shutoff_open=self.shutoff_open,flight_pressure=self.flight_pressure,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)

def estimate(oxidizer):
    return dict(initial_ullage_m3=1.,initial_oxidizer_kg=oxidizer,liquid_density_kg_m3=1141.,temperature_k=180.,gas_constant_j_kg_k=2077.,initial_tank_gas_kg=200000/(2077*180),initial_bottle_gas_kg=1.2*(oxidizer/1141)*200000/(2077*180),maximum_flow_kg_s=.1,regulator_pa=200000.,minimum_feed_pa=100000.,powered=True,failed_shutoff=False,provenance='Documented isothermal helium/LOX engineering estimate; source selector identities, no recovered tank/heat-exchanger flight calibration; total gas included in configured dry mass')
