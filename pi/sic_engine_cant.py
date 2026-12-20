"""AS-512 outboard cant selectors driving bounded engine actuators.

Addresses are flight-source identities. Two-of-three voting, radial 0.5 degree
bias and power/failure response are explicit engineering estimates. This is
not recovered IU relay wiring or a calibrated engine alignment.
"""
import copy,math
COMMANDS={0o151:('A',True),0o131:('B',True),0o147:('C',True),0o34:('A',False),0o127:('B',False)}
class SicEngineCant:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','failed_open','failed_closed','bias_rad','provenance'}:raise ValueError('Complete cant configuration required')
        if type(c['powered']) is not bool or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Cant power/provenance required')
        for key in ('failed_open','failed_closed'):
            if not isinstance(c[key],list) or any(n not in ('A','B','C') for n in c[key]) or len(set(c[key]))!=len(c[key]):raise ValueError('Unique known cant contacts required')
        if set(c['failed_open'])&set(c['failed_closed']):raise ValueError('Conflicting cant contact faults')
        b=c['bias_rad']
        if not isinstance(b,list) or len(b)!=5 or any(not isinstance(row,list) or len(row)!=2 or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v)>math.radians(6) for v in row) for row in b):raise ValueError('Five bounded pitch/yaw cant biases required')
        self.config=copy.deepcopy(c);self.contacts=dict.fromkeys(('A','B','C'),False);self.seconds=0.;self.events=[]
    @property
    def enabled(self):
        c=self.config
        return c['powered'] and sum(n in c['failed_closed'] or self.contacts[n] and n not in c['failed_open'] for n in self.contacts)>=2
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.seconds:raise ValueError('Monotone cant boundary required')
        n,v=COMMANDS[address];self.seconds=seconds;self.contacts[n]=v
        self.events.append(dict(address=address,seconds=seconds,enabled=self.enabled));return True
    def bias(self,index):return self.config['bias_rad'][index][:] if self.enabled else [0.,0.]
    def snapshot(self):return dict(configuration=copy.deepcopy(self.config),contacts=dict(self.contacts),enabled=self.enabled,seconds=self.seconds,events=copy.deepcopy(self.events),flight_calibrated=False)
def estimate(mounts,center=0):
    biases=[]
    for i,m in enumerate(mounts):
        _,y,z=m['location_body_m'];r=math.hypot(y,z)
        if i==center:biases.append([0.,0.]);continue
        if not r:raise ValueError('Outboard cant requires radial engine locations')
        # engine_wrench direction is [cos(p)cos(y), cos(p)sin(y), -sin(p)].
        biases.append([-math.radians(.5)*z/r,math.radians(.5)*y/r])
    return dict(powered=True,failed_open=[],failed_closed=[],bias_rad=biases,provenance='AS-512 IU cant selector addresses; radial 0.5 degree bias and two-of-three voting are documented engineering estimates')
