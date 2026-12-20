"""Estimated S-II start/ready bypass and redundant cutoff relay interface.

Selector identities are AS-512 GFP_DATA_PACK. Start retention and fault
policies are explicit engineering estimates, not reconstructed relay drawings.
"""
import copy,math
COMMANDS={0o34:('start',True),0o7:('start',True),0o63:('cutoff1',True),0o104:('cutoff2',True),0o43:('cutoff1',False),0o6:('cutoff2',False),0o156:('ready_bypass',True),0o14:('ready_bypass',False)}
class SiiEngineRelays:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','engine_ready','failed_open','failed_closed','provenance'}:raise ValueError('Complete S-II relay definition required')
        if any(type(c[k]) is not bool for k in ('powered','engine_ready')):raise ValueError('Explicit ready/power contacts required')
        names={'start','cutoff1','cutoff2','ready_bypass'}
        for key in ('failed_open','failed_closed'):
            if not isinstance(c[key],list) or len(set(c[key]))!=len(c[key]) or any(n not in names for n in c[key]):raise ValueError('Unique known failed contacts required')
        if set(c['failed_open'])&set(c['failed_closed']):raise ValueError('Conflicting contact faults')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Relay provenance required')
        self.config=copy.deepcopy(c);self.contacts={n:False for n in names};self.seconds=0.;self.events=[]
    def actual(self,name):
        return name in self.config['failed_closed'] or (self.contacts[name] and name not in self.config['failed_open'])
    @property
    def drive(self):return self.config['powered'] and self.actual('start') and not(self.actual('cutoff1') or self.actual('cutoff2'))
    def command(self,address,seconds):
        if address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone relay boundary required')
        name,value=COMMANDS[address]
        if name=='start' and self.config['powered'] and not(self.config['engine_ready'] or self.actual('ready_bypass')):raise ValueError('S-II engine-ready interlock inhibits start')
        self.seconds=seconds;self.contacts[name]=value if self.config['powered'] or name.startswith('cutoff') else False
        if name.startswith('cutoff') and self.actual(name):self.contacts['start']=False
        self.events.append(dict(seconds=seconds,address=address,contact=name,level=value));return True
    def set_power(self,powered,seconds):
        if type(powered) is not bool or type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Explicit power at monotone boundary required')
        self.seconds=seconds;self.config['powered']=powered
        if not powered:self.contacts['start']=False;self.contacts['ready_bypass']=False
        self.events.append(dict(seconds=seconds,powered=powered))
    def snapshot(self):return dict(seconds=self.seconds,commands=dict(self.contacts),actual={n:self.actual(n) for n in self.contacts},drive=self.drive,events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():return dict(powered=True,engine_ready=True,failed_open=[],failed_closed=[],provenance='AS-512 start/bypass/cutoff selectors; conditioned ready state and latching/dropout behavior are documented engineering estimates')
