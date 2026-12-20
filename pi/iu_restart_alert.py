"""IU172/005 restart-alert contact and explicit estimated spacecraft lamp.

No pin number or historical lamp resistance is inferred. The powered contact
retains its last commanded level; a command while its supply is absent is lost.
The lamp circuit is independent, with open/short faults and finite power/energy.
"""
import copy,math
COMMANDS={0o172:True,0o5:False}
class IuRestartAlert:
    def __init__(self,c):
        required={'relay_powered','failed_open','failed_closed','connected','voltage_v','minimum_v','resistance_ohm','provenance'}
        if not isinstance(c,dict) or set(c)!=required:raise ValueError('Complete restart alert circuit required')
        for k in ('relay_powered','failed_open','failed_closed','connected'):
            if type(c[k]) is not bool:raise ValueError('Explicit restart circuit states required')
        if c['failed_open'] and c['failed_closed']:raise ValueError('Conflicting restart contact faults')
        for k in ('voltage_v','minimum_v','resistance_ohm'):
            v=c[k]
            if type(v) not in (int,float) or not math.isfinite(v) or v<0 or (k!='voltage_v' and v==0):raise ValueError('Finite physical restart circuit values required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Restart circuit provenance required')
        if not math.isfinite((c['voltage_v']*c['voltage_v'])/c['resistance_ohm']):raise ValueError('Restart circuit power overflow')
        self.config=copy.deepcopy(c);self.commanded=False;self.seconds=0.;self.energy_j=0.;self.events=[]

    @property
    def contact(self):
        c=self.config
        return c['relay_powered'] and (c['failed_closed'] or (self.commanded and not c['failed_open']))
    @property
    def power_w(self):
        c=self.config
        return (c['voltage_v']*c['voltage_v'])/c['resistance_ohm'] if self.contact and c['connected'] else 0.
    @property
    def visible(self):return self.contact and self.config['connected'] and self.config['voltage_v']>=self.config['minimum_v']

    def advance(self,seconds):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Bounded monotone restart circuit time required')
        energy=self.energy_j+(seconds-self.seconds)*self.power_w
        if not math.isfinite(energy):raise ValueError('Restart circuit energy overflow')
        self.energy_j=energy;self.seconds=seconds

    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact restart selector time required')
        if self.config['relay_powered']:self.commanded=COMMANDS[address]
        self.events.append(dict(seconds=seconds,address=address,commanded=self.commanded,contact=self.contact));return True

    def snapshot(self):return dict(seconds=self.seconds,commanded=self.commanded,contact=self.contact,lamp_visible=self.visible,power_w=self.power_w,energy_j=self.energy_j,configuration=copy.deepcopy(self.config),events=copy.deepcopy(self.events),flight_calibrated=False,agc_wiring=False)
