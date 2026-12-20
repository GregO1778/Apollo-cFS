"""Redundant IU S-II engine-control routing, with explicit estimated relay logic.

AS-512 IU034/IU076 assert independent A/B contacts. Either healthy contact
routes FCC outputs to S-II; loss of both returns the command to neutral through
normal actuator slew. This is a documented wiring estimate, not flight calibration.
"""
import copy,math
COMMANDS={0o34:'A',0o76:'B'}
class SiiControlRouting:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','failed_open','failed_closed','provenance'}:raise ValueError('Complete routing configuration required')
        if type(c['powered']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit power and provenance required')
        for k in ('failed_open','failed_closed'):
            if not isinstance(c[k],list) or len(set(c[k]))!=len(c[k]) or any(n not in ('A','B') for n in c[k]):raise ValueError('Unique known relay failures required')
        if set(c['failed_open'])&set(c['failed_closed']):raise ValueError('Conflicting relay failures')
        self.config=copy.deepcopy(c);self.contacts=dict(A=False,B=False);self.seconds=0.;self.events=[]
    @property
    def enabled(self):
        c=self.config
        return c['powered'] and any(n in c['failed_closed'] or v and n not in c['failed_open'] for n,v in self.contacts.items())
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone routing boundary required')
        self.seconds=seconds;self.contacts[COMMANDS[address]]=True
        self.events.append(dict(address=address,seconds=seconds,enabled=self.enabled));return True
    def snapshot(self):return dict(configuration=copy.deepcopy(self.config),contacts=dict(self.contacts),enabled=self.enabled,seconds=self.seconds,events=copy.deepcopy(self.events),flight_calibrated=False)
def estimate():return dict(powered=True,failed_open=[],failed_closed=[],provenance='AS-512 IU034/IU076 identities; either healthy relay routes S-II FCC commands, deenergized neutral through actuator slew: documented engineering estimate')
