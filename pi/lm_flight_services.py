"""Estimated LM EPS transfer and finite APS pressurization interfaces.

AOH 2.5.2.1 requires ascent power before descent-feed disconnection. AOH
2.3 APS describes helium pressurization. Aggregate supply, flow, delays and
trip thresholds below are caller-supplied engineering estimates, not LM-12
calibration. An internal leak removes usable pressure but retains gas aboard.
"""
import copy, math


def positive(x,name,zero=False):
    if type(x) not in (int,float) or not math.isfinite(x) or x<0 or (not zero and x==0):
        raise ValueError('Invalid '+name)
    return float(x)


class LmFlightServices:
    def __init__(self,c):
        fields={'supplies','load_a','minimum_voltage_v','transfer_delay_s','transfer_failed','pressurization','provenance'}
        if not isinstance(c,dict) or set(c)-{'guidance_voltage'}!=fields or not isinstance(c['provenance'],str) or not c['provenance'].strip():
            raise ValueError('Complete flight-services definition and provenance required')
        if type(c['transfer_failed']) is not bool:raise ValueError('Explicit transfer failure required')
        if not isinstance(c['supplies'],dict) or set(c['supplies'])!={'descent','ascent'}:raise ValueError('Both stage supplies required')
        from guidance_voltage import GuidanceVoltage
        self.guidance_voltage=GuidanceVoltage(c['guidance_voltage']) if 'guidance_voltage' in c else None
        self.config=copy.deepcopy(c);self.supplies={}
        for name,s in c['supplies'].items():
            if not isinstance(s,dict) or set(s)!={'powered','failed','voltage_v','capacity_ah','overcurrent_a'} or any(type(s[k]) is not bool for k in ('powered','failed')):
                raise ValueError('Complete stage supply required')
            self.supplies[name]=copy.deepcopy(s)
            for k in ('voltage_v','capacity_ah','overcurrent_a'):positive(s[k],k)
            self.supplies[name].update(used_ah=0.,tripped=False)
        for k in ('load_a','minimum_voltage_v','transfer_delay_s'):positive(c[k],k)
        p=c['pressurization']
        if not isinstance(p,dict) or set(p)!={'helium_kg','flow_kg_s','initial_gas_kg','gas_per_propellant_kg','delay_s','leak_kg_s','failed'} or type(p['failed']) is not bool:
            raise ValueError('Complete finite pressurization model required')
        for k in set(p)-{'failed'}:positive(p[k],k,zero=k in ('delay_s','leak_kg_s'))
        self.helium=p['helium_kg'];self.gas=0.;self.leaked=0.;self.consumed_propellant=0.
        self.power_interrupted=False;self.seconds=0.;self.commanded=None;self.transferred=False;self.detached=False;self.events=[]

    def available(self,name):
        s=self.supplies[name]
        return bool(s['powered'] and not s['failed'] and not s['tripped'] and s['used_ah']<s['capacity_ah'] and s['voltage_v']>=self.config['minimum_voltage_v'])

    def can_sustain_guidance(self,dt=.02):
        """Require supply margin through the next modeled sensor/control interval.

        This is an aggregate engineering interlock, not a voltage-transient model.
        A source that reaches empty exactly at the endpoint cannot deliver the
        endpoint sensor observation. Switching on does not clear a trip/failure.
        """
        positive(dt,'guidance interval')
        if dt>.02000001:raise ValueError('Guidance interval exceeds scheduler step')
        source='ascent' if self.transferred else 'descent';s=self.supplies[source]
        if self.guidance_voltage:
            if not self.guidance_voltage.ready:return False
            candidate=copy.deepcopy(self.guidance_voltage);candidate.advance(dt,s['voltage_v'] if self.power_available else 0.)
            if not candidate.ready or candidate.interrupted:return False
        return (self.power_available and self.config['load_a']<=s['overcurrent_a']
                and s['used_ah']+dt*self.config['load_a']/3600.<s['capacity_ah'])

    def command(self,seconds):
        if abs(seconds-self.seconds)>1e-8:raise ValueError('Services command must use current physical epoch')
        if self.commanded is None:
            self.commanded=seconds;self.events.append(dict(seconds=seconds,event='abort_transfer_and_pressurization_command'))

    @property
    def power_available(self):return self.available('ascent' if self.transferred else 'descent') and (self.transferred or not self.detached)
    @property
    def guidance_available(self):return self.power_available and (self.guidance_voltage is None or self.guidance_voltage.ready)
    @property
    def stage_ready(self):return self.transferred and self.available('ascent')
    @property
    def aps_ready(self):
        required=self.config['pressurization']['initial_gas_kg']+self.consumed_propellant*self.config['pressurization']['gas_per_propellant_kg']
        return self.available('ascent') and self.gas+1e-12>=required

    def next_event(self):
        if self.commanded is None or self.transferred or self.config['transfer_failed']:return None
        due=self.commanded+self.config['transfer_delay_s']
        return due if due>self.seconds+1e-12 else None

    def advance(self,seconds,burned=0.):
        positive(seconds,'epoch',True);positive(burned,'propellant',True)
        if seconds<self.seconds or seconds-self.seconds>.02000001:raise ValueError('Services need monotone 20 ms boundaries')
        start=self.seconds;dt=seconds-start
        source='ascent' if self.transferred else 'descent';s=self.supplies[source];supply_before=copy.deepcopy(s)
        self.power_interrupted=not self.power_available
        if self.available(source):
            if self.config['load_a']>s['overcurrent_a']:
                s['tripped']=True;self.events.append(dict(seconds=start,event=source+'_overcurrent_trip'))
            else:s['used_ah']=min(s['capacity_ah'],s['used_ah']+dt*self.config['load_a']/3600.)
        self.power_interrupted |= not self.power_available
        if self.commanded is not None:
            if not self.transferred and not self.config['transfer_failed'] and seconds+1e-12>=self.commanded+self.config['transfer_delay_s'] and self.available('ascent'):
                self.transferred=True;self.events.append(dict(seconds=seconds,event='ascent_supply_connected'))
            p=self.config['pressurization']
            active=max(0.,seconds-max(start,self.commanded+p['delay_s']))
            if self.power_available and not p['failed']:
                moved=min(self.helium,active*p['flow_kg_s']);self.helium-=moved;self.gas+=moved
        p=self.config['pressurization'];lost=min(self.gas,dt*p['leak_kg_s']);self.gas-=lost;self.leaked+=lost
        if self.guidance_voltage and dt>0:
            live=supply_before['powered'] and not supply_before['failed'] and not supply_before['tripped'] and self.config['load_a']<=supply_before['overcurrent_a']
            powered=min(dt,max(0.,(supply_before['capacity_ah']-supply_before['used_ah'])*3600/self.config['load_a'])) if live else 0.
            interrupted=False
            if powered>0:
                self.guidance_voltage.advance(powered,supply_before['voltage_v']);interrupted|=self.guidance_voltage.interrupted
            if dt-powered>1e-14:
                self.guidance_voltage.advance(dt-powered,0.);interrupted|=self.guidance_voltage.interrupted
            self.power_interrupted |= interrupted
        self.consumed_propellant+=burned;self.seconds=seconds
        return lost

    def disconnect_descent(self,seconds,*,physical_separation=False):
        positive(seconds,'disconnection epoch',True)
        if type(physical_separation) is not bool:raise ValueError('Explicit physical-separation cause required')
        if abs(seconds-self.seconds)>1e-8 or not self.stage_ready:raise ValueError('Ascent supply must be available before deadface')
        if not self.detached:
            self.detached=True
            self.events.append(dict(seconds=seconds,event='descent_supply_cut_at_separation' if physical_separation else 'descent_supply_disconnected'))

    def snapshot(self):
        result=dict(seconds=self.seconds,supplies=copy.deepcopy(self.supplies),transferred=self.transferred,descent_disconnected=self.detached,
            guidance_power_available=self.guidance_available,power_interrupted=self.power_interrupted,aps_pressurized=self.aps_ready,helium_storage_kg=self.helium,helium_tanks_kg=self.gas,
            helium_internal_leak_kg=self.leaked,consumed_propellant_kg=self.consumed_propellant,events=copy.deepcopy(self.events),
            configuration=copy.deepcopy(self.config),flight_calibrated=False)
        if self.guidance_voltage:result['guidance_voltage']=self.guidance_voltage.snapshot()
        return result


def estimate():
    return dict(supplies={n:dict(powered=True,failed=False,voltage_v=28.,capacity_ah=100.,overcurrent_a=100.) for n in ('descent','ascent')},
        load_a=10.,minimum_voltage_v=20.,transfer_delay_s=.02,transfer_failed=False,
        pressurization=dict(helium_kg=2.,flow_kg_s=.5,initial_gas_kg=.01,gas_per_propellant_kg=.001,delay_s=.01,leak_kg_s=0.,failed=False),
        provenance='Engineering estimates for aggregate EPS and finite pressurant interface acceptance; AOH transfer order, not flight-calibrated values')
