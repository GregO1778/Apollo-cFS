"""Explicit engineering approximation of S-IVB start preparation.

Original selectors drive prevalves, chilldown pumps and start-tank recharge.
A bounded settling state responds to measured non-gravitational longitudinal
acceleration. This is a lumped readiness model, not a two-phase flow or pressure
simulation; thresholds and time constants must carry caller provenance.
"""
import copy,math

COMMANDS={0o26:('prevalves_open',False),0o151:('prevalves_open',True),
          0o121:('lox_pump',True),0o42:('lox_pump',False),
          0o71:('fuel_pump',True),0o153:('fuel_pump',False),
          0o15:('recharge',True),0o43:('recharge',False)}

EXTRA_COMMANDS={0o103:('second_burn',True),0o34:('second_burn',False),0o125:('chilldown_closed',True),0o65:('chilldown_closed',False),0o177:('tank_vent',True),0o137:('tank_vent',False)}

class SivbStartPreparation:
    def __init__(self,config):
        positive={'settling_acceleration_m_s2','settling_tau_s','dispersal_tau_s','chill_tau_s','warm_tau_s','recharge_tau_s'}
        fractions={'initial_settled','initial_chill','initial_charge','minimum_settled','minimum_chill','minimum_charge','charge_per_start'}
        keys=positive|fractions|{'provenance'}
        if not isinstance(config,dict) or set(config)-{'hardware','physical_tank'}!=keys:raise ValueError('Complete S-IVB start-preparation model required')
        for k in positive|fractions:
            x=config[k]
            if type(x) not in (int,float) or not math.isfinite(x) or (x<0 if k.startswith('initial_') else x<=0) or k in fractions and x>1:raise ValueError('Invalid S-IVB start-preparation parameter: '+k)
        if config['charge_per_start']>config['minimum_charge']:raise ValueError('Start threshold must cover charge expenditure')
        if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Start-preparation provenance required')
        if 'physical_tank' in config and config['physical_tank'] is None:raise ValueError('Explicit physical tank cannot be null')
        self.physical=config.get('physical_tank')
        if self.physical is not None:
            t=self.physical
            if not isinstance(t,dict) or set(t)!={'capacity_kg','vent_tau_s','provenance'} or any(type(t[k]) not in (int,float) or not math.isfinite(t[k]) or t[k]<=0 for k in ('capacity_kg','vent_tau_s')) or not isinstance(t['provenance'],str) or not t['provenance'].strip():raise ValueError('Explicit physical start-tank capacity, vent response and provenance required')
            if not all(math.isfinite(v) for v in (1/t['vent_tau_s'],t['capacity_kg']/t['vent_tau_s'],t['capacity_kg']/config['recharge_tau_s'])):raise ValueError('Physical tank response overflow')
            self.physical=copy.deepcopy(t)
        h=config.get('hardware',dict(powered=True,failed=[]))
        if not isinstance(h,dict) or set(h)!={'powered','failed'} or type(h['powered']) is not bool or not isinstance(h['failed'],list) or any(n not in ('prevalves_open','lox_pump','fuel_pump','recharge','second_burn','chilldown_closed','tank_vent') for n in h['failed']) or len(set(h['failed']))!=len(h['failed']):raise ValueError('Explicit feed power and unique failed-actuation components required')
        self.hardware=copy.deepcopy(h)
        self.config=copy.deepcopy(config);self.seconds=0.;self.settled=config['initial_settled'];self.chill=[config['initial_chill']]*2;self.charge=config['initial_charge']
        self.prevalves_open=False;self.lox_pump=True;self.fuel_pump=True;self.recharge=False;self.events=[];self.starts=0
        self.acceleration=0.;self.second_burn=False;self.chilldown_closed=False;self.tank_vent=False
        self.recharged_kg=0.;self.vented_kg=0.;self.spent_kg=0.

    def command(self,address,seconds):
        commands={**COMMANDS,**(EXTRA_COMMANDS if self.physical is not None else {})}
        if type(address) is not int or address not in commands:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Start-preparation command requires exact event time')
        name,value=commands[address]
        if address not in EXTRA_COMMANDS or self.hardware['powered']:setattr(self,name,value)
        self.events.append(dict(seconds=seconds,address=address,contact=name,level=value));return True

    def actual(self,name):
        return bool(getattr(self,name) and self.hardware['powered'] and name not in self.hardware['failed'])

    @property
    def retained_gas_delta(self):return self.physical['capacity_kg']*(self.charge-self.config['initial_charge']) if self.physical else 0.

    def advance(self,seconds,acceleration,available_fuel=None):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Start-preparation slice must be monotone and at most 20 ms')
        if type(acceleration) not in (int,float) or not math.isfinite(acceleration):raise ValueError('Finite body-axis specific acceleration required')
        if self.physical is not None and (type(available_fuel) not in (int,float) or not math.isfinite(available_fuel) or available_fuel<0):raise ValueError('Finite liquid inventory required for physical start tank')
        dt=seconds-self.seconds;c=self.config
        target=min(1.,max(0.,acceleration/c['settling_acceleration_m_s2']))
        tau=c['settling_tau_s'] if target>self.settled else c['dispersal_tau_s']
        self.settled=target+(self.settled-target)*math.exp(-dt/tau)
        for i,pump in enumerate((self.actual('lox_pump'),self.actual('fuel_pump'))):
            pump=pump and not (self.physical is not None and self.actual('chilldown_closed'))
            goal=float(pump);tau=c['chill_tau_s'] if pump else c['warm_tau_s']
            self.chill[i]=goal+(self.chill[i]-goal)*math.exp(-dt/tau)
        gained=lost=0.
        if self.physical is None:
            if self.actual('recharge'):self.charge=1.+(self.charge-1.)*math.exp(-dt/c['recharge_tau_s'])
        else:
            cap=self.physical['capacity_kg'];q=self.charge
            a=1/c['recharge_tau_s'] if self.actual('recharge') else 0.
            b=1/self.physical['vent_tau_s'] if self.actual('tank_vent') else 0.
            def response(t):
                if a+b==0:return q,0.
                eq=a/(a+b);decay=math.exp(-(a+b)*t)
                mean_integral=eq*t+(q-eq)*(-math.expm1(-(a+b)*t))/(a+b)
                return eq+(q-eq)*decay,max(0.,cap*a*(t-mean_integral))
            end,gained=response(dt)
            if gained>available_fuel:
                low,high=0.,dt
                for _ in range(48):
                    mid=(low+high)/2
                    if response(mid)[1]>available_fuel:high=mid
                    else:low=mid
                end,_=response(low);end*=math.exp(-b*(dt-low));gained=available_fuel
            lost=max(0.,cap*q+gained-cap*end)
            self.charge=max(0.,min(1.,end));self.recharged_kg+=gained;self.vented_kg+=lost
        self.seconds=seconds;self.acceleration=acceleration
        return dict(fuel_to_gas_kg=gained,vented_kg=lost)

    def start(self):
        c=self.config;missing=[]
        if self.physical is not None:
            if self.starts and not self.actual('second_burn'):missing.append('second-burn relay not authorized')
            if self.actual('tank_vent'):missing.append('start tank vent open')
        if not self.actual('prevalves_open'):missing.append('prevalves closed')
        if self.settled<c['minimum_settled']:missing.append('propellant unsettled')
        if min(self.chill)<c['minimum_chill']:missing.append('feed not chilled')
        if self.charge<c['minimum_charge']:missing.append('start tank not recharged')
        if missing:raise ValueError('S-IVB start rejected: '+', '.join(missing))
        if self.physical is not None:self.spent_kg+=c['charge_per_start']*self.physical['capacity_kg']
        self.charge-=c['charge_per_start'];self.starts+=1
        self.events.append(dict(seconds=self.seconds,kind='start_authorized',number=self.starts,settled=self.settled,chill=self.chill[:],remaining_charge=self.charge))

    def snapshot(self):
        return dict(**({'physical_tank':dict(gas_kg=self.charge*self.physical['capacity_kg'],retained_gas_delta_kg=self.retained_gas_delta,recharged_kg=self.recharged_kg,vented_kg=self.vented_kg,spent_kg=self.spent_kg,second_burn=self.actual('second_burn'),chilldown_closed=self.actual('chilldown_closed'),tank_vent=self.actual('tank_vent'),provenance='Effective hydrogen charge; liquid-to-gas conversion, balanced discharge and normally-open chilldown shutoff are engineering estimates')} if self.physical is not None else {}),**({'hardware':copy.deepcopy(self.hardware),'physical_contacts':{n:self.actual(n) for n in ('prevalves_open','lox_pump','fuel_pump','recharge')}} if 'hardware' in self.config else {}),seconds=self.seconds,settled_fraction=self.settled,chill_fraction=self.chill[:],start_charge_fraction=self.charge,
                    prevalves_open=self.prevalves_open,lox_pump=self.lox_pump,fuel_pump=self.fuel_pump,recharge=self.recharge,starts=self.starts,
                    longitudinal_specific_acceleration_m_s2=self.acceleration,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibration_verified=False,
                    limitations=['Lumped readiness and effective gas mass-flow estimates; no resolved phase change, pressure, redundant valve mechanics or slosh reconstruction'] if self.physical else ['Lumped readiness approximation; no gas/vent mass flow, pressure, redundant valves or slosh reconstruction'])


def engineering_configuration():
    return dict(settling_acceleration_m_s2=.002,settling_tau_s=8.,dispersal_tau_s=60.,chill_tau_s=30.,warm_tau_s=300.,recharge_tau_s=5.,
                initial_settled=1.,initial_chill=1.,initial_charge=1.,minimum_settled=.8,minimum_chill=.8,minimum_charge=.8,charge_per_start=.8,
                provenance='Documented engineering estimates for bounded settling/chill/start-charge dynamics; initial conditioned ground state; GFP_DATA_PACK selector addresses; not measured flight calibration')
