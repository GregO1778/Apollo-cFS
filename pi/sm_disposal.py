"""Autonomous post-separation SM controller with retained RCS inventory.

NASA TN D-7920 p.13 specifies 25 s minus-X and 2 s roll for Apollo 13 onward.
Start delays, power circuits and homogeneous inertia depletion are explicit
engineering estimates. Commands are local sequencer outputs, never AGC writes.
"""
import copy,math
from rigid_body import cross,tensor

def validate(config):
    fields={'circuits','translation_s','roll_s','roll_delay_s','provenance'}
    if not isinstance(config,dict) or set(config)!=fields or not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Explicit SM disposal definition required')
    if not isinstance(config['circuits'],dict) or set(config['circuits'])!={'1','2'}:raise ValueError('Redundant local controllers required')
    for c in config['circuits'].values():
        if not isinstance(c,dict) or set(c)!={'powered','failed'} or any(type(v) is not bool for v in c.values()):raise ValueError('Explicit controller power/failure required')
    for k in ('translation_s','roll_s','roll_delay_s'):
        x=config[k]
        if type(x) not in (int,float) or not math.isfinite(x) or x<0 or (k!='roll_delay_s' and x==0):raise ValueError('Finite disposal timings required')

class SmDisposal:
    def __init__(self,config,rcs,epoch):
        validate(config)
        self.config=copy.deepcopy(config);self.rcs=copy.deepcopy(rcs);self.epoch=epoch;self.impulse=[0.,0.,0.];self.burned=0.;self.steps=0

    def step(self,body,dt):
        if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError("Disposal requires a positive 20 ms slice")
        remaining=dt
        # Split local timer edges independently of AGC clock boundaries.
        while remaining>1e-12 and body.impact is None:
            t=body.seconds-self.epoch
            edges=[x-t for x in (self.config['translation_s'],self.config['roll_delay_s'],self.config['roll_delay_s']+self.config['roll_s']) if x>t+1e-12]
            step=min([remaining]+edges);words=[0,0]
            powered=any(c['powered'] and not c['failed'] for c in self.config['circuits'].values())
            for j in self.rcs.jets:
                torque=cross(j['location_body_m'],[j['thrust_n']*x for x in j['direction_body']])
                fire=(t<self.config['translation_s'] and j['direction_body'][0]<-.9) or (self.config['roll_delay_s']<=t<self.config['roll_delay_s']+self.config['roll_s'] and torque[0]>0 and abs(j['direction_body'][0])<.1)
                if fire:words[j['channel']-5]|=1<<(j['bit']-1)
            # Trial propagation finds surface contact before any inventory commits.
            # Re-evaluate the valve integral for the actual flight duration.
            old_mass=body.mass
            for attempt in range(12):
                trial_rcs=copy.deepcopy(self.rcs);trial_body=copy.deepcopy(body)
                wrench=trial_rcs.step(step,*words,powered,0o77777)
                burned=wrench['burned_kg']
                if burned>=old_mass:raise ValueError('Disposal exhausted structural mass')
                trial_body.mass=old_mass-burned/2
                trial_body.step(step,wrench['force_body_n'],wrench['torque_body_nm'])
                elapsed=trial_body.seconds-body.seconds
                if abs(elapsed-step)<1e-10:break
                if elapsed<=0:raise ValueError('Invalid disposal contact interval')
                step=elapsed
            else:raise ValueError('Disposal contact time did not converge')
            trial_body.mass=old_mass-burned
            if trial_body.rigid:
                ratio=trial_body.mass/old_mass
                trial_body.rigid.inertia,trial_body.rigid.factor=tensor([[ratio*x for x in row] for row in trial_body.rigid.inertia])
            if trial_body.impact:
                trial_body.impact['translational_kinetic_energy_j']=.5*trial_body.mass*sum(v*v for v in trial_body.velocity)
            self.rcs=trial_rcs;body.__dict__.update(trial_body.__dict__)
            self.burned+=burned;self.impulse=[a+b*elapsed for a,b in zip(self.impulse,wrench['force_body_n'])];self.steps+=1;remaining-=elapsed

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config),rcs=self.rcs.snapshot(),burned_kg=self.burned,body_impulse_n_s=self.impulse[:],steps=self.steps,
                    source='https://ntrs.nasa.gov/api/citations/19750012344/downloads/19750012344.pdf, printed p.13',flight_calibrated=False)


def estimate():
    return dict(circuits={str(n):dict(powered=True,failed=False) for n in (1,2)},translation_s=25.,roll_s=2.,roll_delay_s=0.,
        provenance='NASA TN D-7920 post-Apollo-12 durations; immediate start, aggregate redundant supply and homogeneous fuel/inertia depletion are engineering estimates')
