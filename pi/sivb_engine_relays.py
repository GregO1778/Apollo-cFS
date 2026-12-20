"""Estimated S-IVB start/mainstage/cutoff relay interlocks.

Selector identities are AS-512 GFP_DATA_PACK. This is a functional contact
model, not reconstructed J-2 circuitry: either healthy mainstage channel can
maintain run after start is removed; either cutoff dominates; supply loss drops
non-latching start/mainstage contacts. Cutoff memory requires its original reset.
All these circuit policies are explicit engineering estimates.
"""
import copy,math
COMMANDS={0o143:('ready_bypass',True),0o23:('start',True),0o135:('start',False),
          0o163:('mainstage1',True),0o157:('mainstage2',True),0o21:('mainstage2',False),
          0o115:('cutoff1',True),0o54:('cutoff2',True),
          0o162:('cutoff1',False),0o14:('cutoff2',False),0o41:('cutoff2_inhibit',True)}
CONTACTS=('start','mainstage1','mainstage2','cutoff1','cutoff2','ready_bypass','cutoff2_inhibit')
class SivbEngineRelays:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)-{'engine_ready'}!={'powered','failed_open','failed_closed','provenance'}:raise ValueError('Complete S-IVB relay configuration required')
        if type(c['powered']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Relay power and estimate provenance required')
        if type(c.get('engine_ready',True)) is not bool:raise ValueError('Boolean engine-ready contact required')
        for key in ('failed_open','failed_closed'):
            if not isinstance(c[key],list) or any(n not in CONTACTS for n in c[key]) or len(set(c[key]))!=len(c[key]):raise ValueError('Known unique relay failure contacts required')
        if set(c['failed_open'])&set(c['failed_closed']):raise ValueError('Relay cannot be stuck both open and closed')
        self.config=copy.deepcopy(c);self.powered=c['powered'];self.contacts=dict.fromkeys(CONTACTS,False);self.events=[];self.seconds=0.;self.ready=c.get('engine_ready',True)
    def _epoch(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotonic finite relay epoch required')
    def actual(self,name):
        if name not in CONTACTS:raise ValueError('Unknown relay')
        # IU/041 is a different stage address. S-IVB/041 disables channel 2.
        # Estimated contact placement: inhibit blocks the commanded cutoff,
        # but cannot repair a downstream welded cutoff contact.
        if name=='cutoff2' and name not in self.config['failed_closed'] and self.actual('cutoff2_inhibit'):return False
        return name in self.config['failed_closed'] or self.powered and self.contacts[name] and name not in self.config['failed_open']
    @property
    def drive(self):
        return self.powered and not any(self.actual(n) for n in ('cutoff1','cutoff2')) and any(self.actual(n) for n in ('start','mainstage1','mainstage2'))
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        self._epoch(seconds);name,value=COMMANDS[address]
        if name=='start' and value and self.powered and not self.ready:raise ValueError('S-IVB engine-ready interlock inhibits start')
        self.seconds=seconds
        if name in ('cutoff1','cutoff2') or self.powered:self.contacts[name]=value
        # SA-507 printed 6-4: ready bypass resets the control package like cutoff.
        # Readiness and instantaneous reset are explicit functional estimates.
        if name=='ready_bypass' and self.actual(name):
            self.ready=True
            for n in ('start','mainstage1','mainstage2'):self.contacts[n]=False
        if name in ('cutoff1','cutoff2') and value and self.actual(name):
            for n in ('start','mainstage1','mainstage2'):self.contacts[n]=False
        self.events.append(dict(seconds=seconds,address=address,contact=name,command=value,actual=self.actual(name),drive=self.drive))
        return True
    def set_power(self,powered,seconds):
        if type(powered) is not bool:raise ValueError('Boolean relay supply required')
        self._epoch(seconds);self.seconds=seconds;self.powered=powered
        if not powered:self.contacts['ready_bypass']=False;self.ready=self.config.get('engine_ready',True)
        if not powered:
            for n in ('start','mainstage1','mainstage2'):self.contacts[n]=False
        self.events.append(dict(seconds=seconds,powered=powered,drive=self.drive))
    def snapshot(self):
        return dict(seconds=self.seconds,powered=self.powered,engine_ready=self.ready,commanded=copy.deepcopy(self.contacts),actual={n:self.actual(n) for n in CONTACTS},drive=self.drive,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():
    return dict(powered=True,failed_open=[],failed_closed=[],engine_ready=True,provenance='SA-507 printed 6-4 ready-bypass reset; AS-512 selector identities; OR mainstage continuity, cutoff dominance and deenergized drop-out are documented engineering estimates, not J-2 circuit reconstruction')
