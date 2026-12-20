"""Finite S-II hydrogen pressurant and lumped feed conditioning estimates.

AS512 SII/061 selects high-pressure venting, /054 stops recirculation,
and /134 closes chilldown. SA-507 describes return-to-tank recirculation
and engine-derived hydrogen pressurant. Parameters below are estimates;
isothermal tank gas and lumped thermal capacities are not flight calibration.
"""
import copy,math
COMMANDS={0o61:'high_vent',0o54:'recirculation_off',0o134:'chilldown_close'}
class SiiTankFeed:
    def __init__(self,c):
        numeric={'initial_fuel_kg','liquid_density_kg_m3','initial_ullage_m3','gas_temperature_k','gas_constant_j_kg_k','initial_pressure_pa','regulator_pa','low_relief_pa','high_relief_pa','minimum_feed_pa','gas_flow_per_engine_kg_s','vent_flow_kg_s','vaporization_j_kg','initial_feed_temperature_k','liquid_temperature_k','maximum_feed_temperature_k','feed_capacity_j_k','feed_heat_w','recirculation_cooling_w','chilldown_cooling_w','engine_cooling_w','pump_w','battery_j'}
        flags={'powered','failed_vent_closed','failed_chilldown_closed'}
        if not isinstance(c,dict) or set(c)!=numeric|flags|{'failed_pumps','provenance'}:raise ValueError('Complete S-II tank/feed definition required')
        if any(type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0 for k in numeric):raise ValueError('Positive finite S-II tank/feed parameters required')
        if any(type(c[k]) is not bool for k in flags):raise ValueError('Explicit tank/feed electrical faults required')
        if not isinstance(c['failed_pumps'],list) or len(set(c['failed_pumps']))!=len(c['failed_pumps']) or any(type(i) is not int or not 0<=i<5 for i in c['failed_pumps']):raise ValueError('Unique physical recirculation pump indices required')
        if not c['minimum_feed_pa']<c['low_relief_pa']<c['regulator_pa']<c['high_relief_pa'] or not c['liquid_temperature_k']<=c['initial_feed_temperature_k']<c['maximum_feed_temperature_k']:raise ValueError('Ordered pressure and thermal limits required')
        rt=c['gas_constant_j_kg_k']*c['gas_temperature_k']
        if not math.isfinite(rt) or c['regulator_pa']/(c['liquid_density_kg_m3']*rt)>=1:raise ValueError('Finite gas/liquid density separation required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('S-II estimate provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.high_vent=False;self.recirculation=True;self.chilldown=True
        self.initial_gas=c['initial_pressure_pa']*c['initial_ullage_m3']/rt;self.gas=self.initial_gas;self.volume=c['initial_ullage_m3'];self.fuel=c['initial_fuel_kg']
        self.drawn=0.;self.vented=0.;self.generator_heat=0.;self.temperature=[c['initial_feed_temperature_k']]*5;self.heat=[0.]*5;self.removed=[0.]*5
        self.battery=c['battery_j'];self.electrical_used=0.;self.events=[]
    @property
    def pressure(self):return self.gas*self.config['gas_constant_j_kg_k']*self.config['gas_temperature_k']/self.volume
    @property
    def retained_gas_delta(self):return self.gas-self.initial_gas
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact S-II tank/feed selector epoch required')
        if self.config['powered']:
            if address==0o61:self.high_vent=True
            elif address==0o54:self.recirculation=False
            else:self.chilldown=False
        self.events.append(dict(seconds=seconds,address=address,powered=self.config['powered']));return True
    def advance(self,seconds,fuel,fractions):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone 20 ms S-II feed boundary required')
        if type(fuel) not in (int,float) or not math.isfinite(fuel) or not 0<=fuel<=self.fuel+1e-8:raise ValueError('Monotone liquid hydrogen inventory required')
        if not isinstance(fractions,list) or len(fractions)!=5 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<=1 for v in fractions):raise ValueError('Five physical engine fractions required')
        c=self.config;dt=seconds-self.seconds;rt=c['gas_constant_j_kg_k']*c['gas_temperature_k'];rho=c['liquid_density_kg_m3']
        volume=c['initial_ullage_m3']+(c['initial_fuel_kg']-fuel)/rho
        needed=max(0.,(c['regulator_pa']*volume/rt-self.gas)/(1-c['regulator_pa']/(rho*rt)))
        draw=min(fuel,needed,c['gas_flow_per_engine_kg_s']*sum(fractions)*dt)
        volume+=draw/rho;gas=self.gas+draw
        relief=c['high_relief_pa'] if self.high_vent and c['powered'] else c['low_relief_pa']
        vent=min(gas,c['vent_flow_kg_s']*dt,max(0.,gas-relief*volume/rt)) if not c['failed_vent_closed'] else 0.
        pumps=[c['powered'] and self.recirculation and i not in c['failed_pumps'] for i in range(5)]
        requested=sum(pumps)*c['pump_w']*dt;used=min(self.battery,requested);fraction=used/requested if requested else 0.
        for i in range(5):
            heat=c['feed_heat_w']*dt
            cooling=(c['recirculation_cooling_w']*fraction if pumps[i] else 0.)+(c['chilldown_cooling_w'] if self.chilldown and not c['failed_chilldown_closed'] else 0.)+c['engine_cooling_w']*fractions[i]
            removed=min(max(0.,(self.temperature[i]-c['liquid_temperature_k'])*c['feed_capacity_j_k']+heat),cooling*dt) if fuel>draw else 0.
            self.temperature[i]+=(heat-removed)/c['feed_capacity_j_k'];self.heat[i]+=heat;self.removed[i]+=removed
        self.battery-=used;self.electrical_used+=used;self.volume=volume;self.gas=gas-vent;self.fuel=fuel-draw;self.drawn+=draw;self.vented+=vent;self.generator_heat+=draw*c['vaporization_j_kg'];self.seconds=seconds
        return dict(fuel_to_gas_kg=draw,vented_kg=vent)
    def feed_available(self,i):
        return not (self.recirculation and self.config['powered']) and self.pressure>=self.config['minimum_feed_pa'] and self.temperature[i]<=self.config['maximum_feed_temperature_k']
    def snapshot(self):return dict(seconds=self.seconds,pressure_pa=self.pressure,high_vent=self.high_vent,recirculation=self.recirculation,chilldown=self.chilldown,initial_gas_kg=self.initial_gas,gas_kg=self.gas,retained_gas_delta_kg=self.retained_gas_delta,fuel_to_gas_kg=self.drawn,vented_kg=self.vented,ullage_m3=self.volume,feed_temperature_k=self.temperature[:],feed_heat_j=self.heat[:],feed_removed_j=self.removed[:],generator_heat_j=self.generator_heat,battery_j=self.battery,electrical_used_j=self.electrical_used,feed_available=[self.feed_available(i) for i in range(5)],events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False,limitations=['Isothermal hydrogen gas and fixed liquid temperature; aggregate engine heat supply, not recovered flight heat-transfer calibration','Gas redistribution uses stage dry-mass geometry; zero resultant vent thrust is an estimate'])
def estimate(fuel):
    return dict(initial_fuel_kg=fuel,liquid_density_kg_m3=71.,initial_ullage_m3=.1,gas_temperature_k=100.,gas_constant_j_kg_k=4124.,initial_pressure_pa=200000.,regulator_pa=220000.,low_relief_pa=210000.,high_relief_pa=240000.,minimum_feed_pa=100000.,gas_flow_per_engine_kg_s=.01,vent_flow_kg_s=.01,vaporization_j_kg=445000.,initial_feed_temperature_k=20.,liquid_temperature_k=20.,maximum_feed_temperature_k=30.,feed_capacity_j_k=100.,feed_heat_w=5.,recirculation_cooling_w=50.,chilldown_cooling_w=10.,engine_cooling_w=100.,pump_w=50.,battery_j=1000000.,powered=True,failed_vent_closed=False,failed_chilldown_closed=False,failed_pumps=[],provenance='SA-507 return-to-tank recirculation and engine-derived hydrogen pressurant architecture; AS512 selector identities; all lumped pressure/thermal/flow/electrical parameters are explicit engineering estimates, not flight calibration')
