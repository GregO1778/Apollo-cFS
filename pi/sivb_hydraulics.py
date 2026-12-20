"""Estimated finite S-IVB hydraulic/electrical gimbal supply.

SA507 section 6 gives engine-driven 8 gpm and auxiliary 1.5 gpm pumps,
with coast thermostat thresholds +10/+40 F. AS512 selectors 174/074
control auxiliary flight mode. Pressure/work storage, thermal losses,
battery capacity and motor efficiency are explicitly estimated.
"""
import copy,math
COMMANDS={0o174:True,0o74:False}
class SivbHydraulics:
    def __init__(self,c):
        numeric={'capacity_j','initial_fraction','main_pump_w','aux_pump_w','work_j_rad','leak_w','battery_j','motor_efficiency','initial_temperature_c','ambient_temperature_c','thermal_capacity_j_k','thermal_loss_w_k'}
        flags={'powered','main_pump_failed','aux_pump_failed'}
        if not isinstance(c,dict) or set(c)!=numeric|flags|{'provenance'}:raise ValueError('Complete S-IVB hydraulic definition required')
        for k in numeric:
            x=c[k]
            if type(x) not in (int,float) or not math.isfinite(x):raise ValueError('Finite hydraulic parameter required')
            if 'temperature' not in k and (x<0 or k not in ('initial_fraction','leak_w','battery_j','thermal_loss_w_k') and x==0):raise ValueError('Nonnegative hydraulic parameter required')
        if not 0<=c['initial_fraction']<=1 or not 0<c['motor_efficiency']<=1 or any(type(c[k]) is not bool for k in flags):raise ValueError('Bounded fractions and explicit pump power required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Hydraulic provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.mode=True;self.thermostat=c['initial_temperature_c']<=-12.2222222222;self.temperature=c['initial_temperature_c']
        self.energy=c['capacity_j']*c['initial_fraction'];self.battery=c['battery_j'];self.input_j=0.;self.used_j=0.;self.lost_j=0.;self.electrical_used_j=0.;self.events=[];self.aux_running=False
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact hydraulic selector epoch required')
        if self.config['powered']:self.mode=COMMANDS[address]
        self.events.append(dict(seconds=seconds,address=address,enabled=self.mode));return True
    def advance(self,seconds,fraction):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone 20 ms hydraulic boundary required')
        if type(fraction) not in (int,float) or not math.isfinite(fraction) or not 0<=fraction<=1:raise ValueError('Physical engine pump fraction required')
        c=self.config;dt=seconds-self.seconds
        if self.temperature<=-12.2222222222:self.thermostat=True
        elif self.temperature>=4.4444444444:self.thermostat=False
        self.aux_running=bool(c['powered'] and self.mode and self.thermostat and not c['aux_pump_failed'] and self.battery>0)
        electrical=min(self.battery,c['aux_pump_w']*dt/c['motor_efficiency']) if self.aux_running else 0.
        self.battery-=electrical;self.electrical_used_j+=electrical
        added=(0. if c['main_pump_failed'] else c['main_pump_w']*fraction*dt)+electrical*c['motor_efficiency']
        total=self.energy+added;spill=max(0.,total-c['capacity_j']);leak=min(c['leak_w']*dt,total-spill)
        self.energy=total-spill-leak;self.input_j+=added;self.lost_j+=spill+leak
        # Dissipated hydraulic work and motor losses heat the lumped reservoir.
        heat=electrical*(1-c['motor_efficiency'])+spill+leak
        decay=c['thermal_loss_w_k']*dt/c['thermal_capacity_j_k']
        factor=-math.expm1(-decay)/decay if decay else 1.
        self.temperature=c['ambient_temperature_c']+(self.temperature-c['ambient_temperature_c'])*math.exp(-decay)+heat/c['thermal_capacity_j_k']*factor
        self.seconds=seconds
    def time_fraction(self,dt,maximum_rate):
        c=self.config
        if not c['powered'] or not dt or not maximum_rate:return 0.
        return min(1.,math.sqrt(self.energy/c['capacity_j']),self.energy/(c['work_j_rad']*maximum_rate*dt))
    def consume(self,angle):
        if type(angle) not in (int,float) or not math.isfinite(angle) or angle<0:raise ValueError('Finite angular travel required')
        work=angle*self.config['work_j_rad']
        if work>self.energy+1e-8:raise ValueError('Insufficient hydraulic work')
        self.energy=max(0.,self.energy-work);self.used_j+=work
        self.temperature+=work/self.config['thermal_capacity_j_k']
    def snapshot(self):
        return dict(seconds=self.seconds,flight_mode=self.mode,thermostat=self.thermostat,aux_running=self.aux_running,temperature_c=self.temperature,reserve_j=self.energy,battery_j=self.battery,electrical_used_j=self.electrical_used_j,input_j=self.input_j,used_j=self.used_j,lost_j=self.lost_j,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():
    pressure=3500*6894.757293168
    return dict(capacity_j=24000.,initial_fraction=1.,main_pump_w=pressure*8*.003785411784/60,aux_pump_w=pressure*1.5*.003785411784/60,work_j_rad=10000.,leak_w=1.,battery_j=3600000.,motor_efficiency=.7,initial_temperature_c=-15.,ambient_temperature_c=-20.,thermal_capacity_j_k=10000.,thermal_loss_w_k=5.,powered=True,main_pump_failed=False,aux_pump_failed=False,provenance='SA507 section 6 pump flows and 10/40 F thermostat; AS512 174/074 contacts; pressure, work, thermal and battery parameters are documented engineering estimates, not flight calibration')
