"""Estimated Q-ball pressure-difference transducer and original power-off contact.

The AS512 IU/177 contact removes power. The ideal differential law, gain,
minimum dynamic pressure and mounting are explicit engineering estimates;
this is not a reconstruction of the eight-port flight calibration.
"""
import copy
import math

class QBall:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'powered','failed_power_off','mount_body_m','attachment','gain','minimum_dynamic_pressure_pa','provenance'}:
            raise ValueError('Complete Q-ball interface configuration required')
        if any(type(c[k]) is not bool for k in ('powered','failed_power_off')) or c['attachment'] not in ('payload','tower'):
            raise ValueError('Explicit Q-ball power, fault and attachment required')
        if not isinstance(c['mount_body_m'],list) or len(c['mount_body_m'])!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in c['mount_body_m']):
            raise ValueError('Finite Q-ball mount required')
        if any(type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0 for k in ('gain','minimum_dynamic_pressure_pa')):
            raise ValueError('Positive Q-ball transducer parameters required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Q-ball estimate provenance required')
        self.config=copy.deepcopy(c);self.seconds=0.;self.commanded_off=False;self.connected=True;self.valid=False
        self.dynamic_pressure=0.;self.angles=None;self.differential=None;self.events=[]
    def command(self,address,seconds):
        if type(address) is not int or address!=0o177:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Exact Q-ball selector epoch required')
        self.commanded_off=True
        if not self.config['failed_power_off']:self.valid=False;self.angles=None;self.differential=None
        self.events.append(dict(seconds=seconds,address=address,powered=self.powered));return True
    @property
    def powered(self):return self.config['powered'] and (not self.commanded_off or self.config['failed_power_off'])
    def advance(self,seconds,density,relative_body,connected):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Monotone Q-ball sampling boundary required')
        if type(density) not in (int,float) or not math.isfinite(density) or density<0 or type(connected) is not bool:raise ValueError('Finite density and explicit attachment required')
        if not isinstance(relative_body,(list,tuple)) or len(relative_body)!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in relative_body):raise ValueError('Finite physical air velocity required')
        self.seconds=seconds;self.connected=connected;self.dynamic_pressure=.5*density*sum(v*v for v in relative_body)
        self.valid=self.powered and connected and self.dynamic_pressure>=self.config['minimum_dynamic_pressure_pa'] and relative_body[0]>0
        if self.valid:
            x,y,z=relative_body;self.angles=[math.atan2(z,x),math.atan2(y,x)]
            self.differential=[self.config['gain']*self.dynamic_pressure*math.sin(2*a) for a in self.angles]
        else:self.angles=None;self.differential=None
    def snapshot(self):
        return dict(seconds=self.seconds,powered=self.powered,connected=self.connected,valid=self.valid,dynamic_pressure_pa=self.dynamic_pressure,angles_rad=copy.deepcopy(self.angles),differential_pa=copy.deepcopy(self.differential),events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)

def estimate():
    return dict(powered=True,failed_power_off=False,mount_body_m=[12.,0.,0.],attachment='payload',gain=1.,minimum_dynamic_pressure_pa=1.,provenance='AS512 IU/177 power-off identity; synthetic payload mount, ideal q*sin(2 alpha) pressure difference and 1 Pa validity threshold; not eight-port flight calibration')
