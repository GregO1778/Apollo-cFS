"""Finite S-IC RP-1 helium supply with original sequenced flow valves.

SA-507 printed 4-11/12: valve 1 before launch, IU sequences 2/3/4;
valve 5 opens below 19.5 psia and closes at 21.5 psia. Lumped isothermal
flow conductance, gas temperature/inventory and feed threshold are estimates.
Gas stays aboard within configured dry mass; no relief/heat-exchanger model.
"""
import copy,math
COMMANDS={0o2:2,0o55:3,0o35:4}
PSI=6894.757293168
class SicFuelPressure:
    def __init__(self,c):
        nums={'initial_fuel_kg','density_kg_m3','ullage_m3','temperature_k','tank_gas_kg','bottle_gas_kg','valve_flow_kg_s','minimum_feed_pa'}
        if not isinstance(c,dict) or set(c)!=nums|{'powered','failed_valves','provenance'}:raise ValueError('Complete S-IC fuel pressurization definition required')
        for k in nums:
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive finite fuel pressure parameter required')
        if c['minimum_feed_pa']>=19.5*PSI:raise ValueError('Feed threshold must be below backup switch setpoint')
        if type(c['powered']) is not bool or not isinstance(c['failed_valves'],list) or any(type(i) is not int or i not in range(1,6) for i in c['failed_valves']) or len(set(c['failed_valves']))!=len(c['failed_valves']):raise ValueError('Explicit power/unique valve faults required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Pressure provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.fuel=c['initial_fuel_kg'];self.tank=c['tank_gas_kg'];self.bottle=c['bottle_gas_kg'];self.volume=c['ullage_m3'];self.valves=[True,False,False,False,False];self.events=[]
        if not math.isfinite(self.pressure) or not math.isfinite(c['ullage_m3']+self.fuel/c['density_kg_m3']):raise ValueError('Derived pressure overflow')
    @property
    def pressure(self):return self.tank*2077.*self.config['temperature_k']/self.volume
    @property
    def feed_available(self):return self.pressure>=self.config['minimum_feed_pa']
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Fuel pressure requires exact command boundary')
        valve=COMMANDS[address];self.valves[valve-1]=True;self.events.append(dict(address=address,seconds=seconds,valve=valve));return True
    def advance(self,seconds,fuel):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone 20 ms pressure interval required')
        if type(fuel) not in (int,float) or not math.isfinite(fuel) or not 0<=fuel<=self.fuel+1e-9:raise ValueError('Monotone fuel inventory required')
        c=self.config;volume=c['ullage_m3']+(c['initial_fuel_kg']-fuel)/c['density_kg_m3'];pressure=self.tank*2077*c['temperature_k']/volume
        if pressure<19.5*PSI:self.valves[4]=True
        elif pressure>=21.5*PSI:self.valves[4]=False
        opened=sum(v and i+1 not in c['failed_valves'] for i,v in enumerate(self.valves)) if c['powered'] else 0
        # Estimated conductance falls with remaining cold helium pressure.
        flow=opened*c['valve_flow_kg_s']*math.sqrt(self.bottle/c['bottle_gas_kg'])
        target=21.5*PSI*volume/(2077*c['temperature_k'])
        moved=min(self.bottle,flow*(seconds-self.seconds),max(0.,target-self.tank))
        self.bottle-=moved;self.tank+=moved;self.volume=volume;self.fuel=fuel;self.seconds=seconds
    def snapshot(self):return dict(seconds=self.seconds,pressure_pa=self.pressure,feed_available=self.feed_available,tank_gas_kg=self.tank,bottle_gas_kg=self.bottle,valves=self.valves[:],events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate(fuel):
    return dict(initial_fuel_kg=fuel,density_kg_m3=810.,ullage_m3=max(.01,fuel/810*.03),temperature_k=300.,tank_gas_kg=21.5*PSI*max(.01,fuel/810*.03)/(2077*300),bottle_gas_kg=1.3*21.5*PSI*(fuel/810)/(2077*300),valve_flow_kg_s=max(.001,fuel/810*21.5*PSI/(2077*300)/100),minimum_feed_pa=10*PSI,powered=True,failed_valves=[],provenance='SA-507 printed 4-11/12 valve sequence and 19.5/21.5 psia switch; all gas inventories, thermal/flow law and 10 psia feed threshold are documented engineering estimates')
