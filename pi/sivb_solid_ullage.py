"""S-IVB two finite solid ullage rockets and charged ignition circuits.

SA-507 printed section 6: two 58.8 lb grains, 3.87 s burn, 3390 lbf each.
Constant thrust/flow, mounts and electrical delay are engineering estimates.
Unspent firing rockets cannot be jettisoned by this bounded model: released
powered-body propagation is not implemented and must never be silently lost.
"""
import copy,math
from saturn_jettison import UllageJettison
COMMANDS={0o164:0o144,0o124:0o32}
class SolidUllage:
    def __init__(self,c):
        if not isinstance(c,dict) or set(c)!={'rockets','provenance'} or not isinstance(c['rockets'],list) or len(c['rockets'])!=2:raise ValueError('Two solid ullage rockets required')
        if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Solid ullage provenance required')
        self.config=copy.deepcopy(c);self.rockets=[];self.seconds=0.;self.events=[]
        for r in c['rockets']:
            if not isinstance(r,dict) or set(r)!={'fuel_kg','burn_s','thrust_n','powered','failed','igniter','location_body_m','direction_body'}:raise ValueError('Complete solid rocket definition required')
            for k in ('fuel_kg','burn_s','thrust_n'):
                if type(r[k]) not in (int,float) or not math.isfinite(r[k]) or r[k]<=0:raise ValueError('Positive finite solid performance required')
            if any(type(r[k]) is not bool for k in ('powered','failed')):raise ValueError('Explicit igniter power/failure required')
            for k in ('location_body_m','direction_body'):
                if not isinstance(r[k],list) or len(r[k])!=3 or any(type(v) not in (int,float) or not math.isfinite(v) for v in r[k]):raise ValueError('Finite solid rocket mount required')
            if abs(sum(v*v for v in r['direction_body'])-1)>1e-10:raise ValueError('Unit thrust direction required')
            self.rockets.append(dict(circuit=UllageJettison(r['igniter']),fuel=r['fuel_kg'],burned=0.,impulse=0.,ignited=None))
    @property
    def burned(self):return sum(r['burned'] for r in self.rockets)
    @property
    def active(self):return any(r['ignited'] is not None and r['fuel']>1e-12 for r in self.rockets)
    def command(self,address,seconds):
        if type(address) is not int or address not in COMMANDS:return False
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or abs(seconds-self.seconds)>1e-8:raise ValueError('Solid ignition requires current epoch')
        for c,r in zip(self.config['rockets'],self.rockets):
            if c['powered'] and not c['failed']:r['circuit'].command(COMMANDS[address])
        self.events.append(dict(seconds=seconds,address=address));return True
    def advance(self,seconds,attached=True):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not self.seconds<=seconds<=self.seconds+.02000001:raise ValueError('Solid rocket requires monotone 20 ms slice')
        if type(attached) is not bool or not attached and self.active:raise ValueError('Powered released ullage rocket propagation unsupported')
        for c,r in zip(self.config['rockets'],self.rockets):
            circuit=r['circuit']
            if not c['powered'] or c['failed']:
                circuit.charge=False; circuit.fire=False
            circuit.advance(seconds)
            if circuit.released and r['ignited'] is None:
                if not attached:raise ValueError('Ignition after ullage package jettison')
                r['ignited']=circuit.release_due
            if r['ignited'] is not None and attached:
                dt=max(0.,seconds-max(self.seconds,r['ignited']));burn=min(r['fuel'],dt*c['fuel_kg']/c['burn_s'])
                r['fuel']-=burn;r['burned']+=burn;r['impulse']+=burn*c['burn_s']*c['thrust_n']/c['fuel_kg']
        self.seconds=seconds
    def snapshot(self):return dict(seconds=self.seconds,burned_kg=self.burned,active=self.active,rockets=[dict(**{k:v for k,v in r.items() if k!='circuit'},igniter=r['circuit'].snapshot()) for r in self.rockets],events=copy.deepcopy(self.events),configuration=copy.deepcopy(self.config),flight_calibrated=False)
def estimate():
    ignition=dict(mass_kg=1.,supply_v=2300.,capacitance_f=1e-6,charge_resistance_ohm=100000.,leak_resistance_ohm=1e9,minimum_fire_energy_j=1.,release_delay_s=.001,provenance='Source 2300 V EBW charging; C/R/threshold/delay are documented engineering estimates')
    return dict(rockets=[dict(fuel_kg=58.8*.45359237,burn_s=3.87,thrust_n=3390*4.4482216152605,powered=True,failed=False,igniter=copy.deepcopy(ignition),location_body_m=[67.,0.,sign*3.3],direction_body=[math.cos(math.radians(10)),0.,sign*math.sin(math.radians(10))]) for sign in (-1,1)],provenance='SA-507 section 6 nominal two solid rockets, 58.8 lb, 3.87 s, 3390 lbf; flat burn and 10-degree cant/mount are documented engineering estimates')
