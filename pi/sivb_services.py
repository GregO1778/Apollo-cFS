"""Finite S-IVB pneumatic purge and pressurant-conditioning service estimate.

SA-507 section 6 supplies the helium plumbing architecture. Original AS-512
selectors identify first-burn, bypass-control and pump-purge contacts. The relay
truth table, flows, thermal response and purge readiness below are engineering
estimates, not recovered J-2 wiring or measured flight calibration.
"""
import copy,math
COMMANDS={0o31:('first_burn',True),0o51:('first_burn',False),0o161:('bypass_enabled',True),0o22:('purge_enabled',True),0o75:('purge_enabled',False)}
class SivbServices:
    def __init__(self,c):
        nums={'helium_kg','purge_flow_kg_s','cold_temperature_k','hot_temperature_k','thermal_tau_s','bypass_fraction','initial_purge_charge_kg','required_purge_kg'}
        if not isinstance(c,dict) or set(c)!=nums|{'powered','failed','provenance'}:raise ValueError('Complete finite S-IVB services required')
        for k in nums:
            if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<0 or k not in ('initial_purge_charge_kg','bypass_fraction') and c[k]==0:raise ValueError('Invalid service parameter: '+k)
        if c['hot_temperature_k']<c['cold_temperature_k'] or c['bypass_fraction']>1:raise ValueError('Invalid heat-exchanger envelope')
        if type(c['powered']) is not bool or not isinstance(c['failed'],list) or len(set(c['failed']))!=len(c['failed']) or any(n not in ('first_burn','bypass_enabled','purge_enabled') for n in c['failed']):raise ValueError('Explicit known service faults required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Service estimate provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.helium=c['helium_kg'];self.vented=0.;self.charge=c['initial_purge_charge_kg'];self.temperature=c['cold_temperature_k'];self.contacts=dict(first_burn=False,bypass_enabled=False,purge_enabled=False);self.events=[];self.starts=0
    def actual(self,n):return self.config['powered'] and n not in self.config['failed'] and self.contacts[n]
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact service boundary required')
        n,v=COMMANDS[address];self.contacts[n]=v;self.events.append(dict(seconds=seconds,address=address,contact=n,actual=self.actual(n)));return True
    @property
    def ready(self):return self.charge+1e-12>=self.config['required_purge_kg']
    def start(self):
        if not self.ready:raise ValueError('S-IVB start inhibited: pump purge not qualified')
        self.charge=0.;self.starts+=1
    def advance(self,seconds,fraction):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone service slice at most 20 ms required')
        if type(fraction) not in (int,float) or not math.isfinite(fraction) or not 0<=fraction<=1:raise ValueError('Actual engine fraction required')
        c=self.config;dt=seconds-self.seconds
        # Estimated first-burn interlock prevents coast purge during mainstage.
        flow=min(self.helium,c['purge_flow_kg_s']*dt) if self.actual('purge_enabled') and not self.actual('first_burn') and fraction<.01 else 0.
        self.helium-=flow;self.vented+=flow;self.charge+=flow
        bypass=c['bypass_fraction'] if self.actual('bypass_enabled') and not self.actual('first_burn') else 0.
        target=c['cold_temperature_k']+(c['hot_temperature_k']-c['cold_temperature_k'])*fraction*(1-bypass)
        self.temperature=target+(self.temperature-target)*math.exp(-dt/c['thermal_tau_s']);self.seconds=seconds
        return flow
    def snapshot(self):return dict(seconds=self.seconds,configuration=copy.deepcopy(self.config),contacts=dict(self.contacts),actual={n:self.actual(n) for n in self.contacts},helium_kg=self.helium,vented_kg=self.vented,purge_charge_kg=self.charge,start_ready=self.ready,starts=self.starts,inlet_temperature_k=self.temperature,events=copy.deepcopy(self.events),flight_calibrated=False)
def estimate():return dict(helium_kg=.2,purge_flow_kg_s=.0001,cold_temperature_k=180.,hot_temperature_k=300.,thermal_tau_s=2.,bypass_fraction=.25,initial_purge_charge_kg=.002,required_purge_kg=.002,powered=True,failed=[],provenance='SA-507 helium purge/heat-exchanger architecture and original selector identities; synthetic finite inventory, thermal constants, first-burn interlock and purge-qualified restart are documented engineering estimates; balanced zero-resultant purge exhaust, initial helium included in stage dry mass')
