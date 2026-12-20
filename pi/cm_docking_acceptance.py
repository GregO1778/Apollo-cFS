"""Original Artemis translation -> physical capture/retraction/undocking bench.

The passive target is an estimated ascent-stage mass, not an initialized LM
computer. This qualifies terminal docking mechanics, not orbital rendezvous.
"""
import argparse,copy,hashlib,json,math
from pathlib import Path
from original_runtime import Computer
from csm_control_acceptance import configuration
from csm_rcs_vehicle import CsmRcsVehicle
from spacecraft_docking import DockingJoint,configuration as docking_configuration
from run_csm_rcs_cfs_acceptance import feedback
from p27_inputs import KEYS
from saturn_navigation_acceptance import model_source_identity


def run(computer=None,progress=None):
    c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'))
    a=CsmRcsVehicle(configuration());target=configuration();target.pop('navigation')
    target['dry_mass_kg']=4400.;target['computer_control_enabled']=False
    target['position_m'][0]+=6.8
    target['dry_inertia_kg_m2']=[[6000.,0,0],[0,5000.,0],[0,0,6000.]]
    target['provenance']='Passive synthetic 5000 kg ascent-stage target; estimated inertia and port geometry, no original LM control or rendezvous'
    b=CsmRcsVehicle(target);joint=DockingJoint(docking_configuration())
    samples=[];digest=hashlib.sha256();frames=0;maximum_moment=0.;before=model_source_identity()
    source=Path('references/Apollo-docking-NASA-TN-D-6854.pdf')
    if hashlib.sha256(source.read_bytes()).hexdigest()!=joint.snapshot()['source_sha256']:raise ValueError('Docking source changed')
    def advance(duration):
        nonlocal frames,maximum_moment
        for _ in range(round(duration/.02)):
            start=a.seconds;c.advance(.02,ceil_boundary=True);rows=c.command(dict(command='wire_drain'))['frames'];end=c.lib.cpu_cycles();hz=float(c.hz)
            frames+=len(rows)
            for row in rows:digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
            fa,fb=joint.evaluate(a,b,end/hz-start)
            maximum_moment=max(maximum_moment,math.hypot(*joint.last['internal_moment_residual_nm']))
            a.set_external_wrench(*fa);b.set_external_wrench(*fb)
            a.propagate(rows,end,hz)
            while end/hz>b.seconds:b.step(min(.02,end/hz-b.seconds))
            def pulse(counter,kind):
                if c.lib.cpu_pulse(counter,kind):raise ValueError('Docking sensor pulse rejected')
            feedback(a,a.seconds-start,pulse)
    def sample(name):
        d=dict(name=name,seconds=a.seconds,joint=joint.snapshot(),cm_position_m=a.position[:],target_position_m=b.position[:],
               cm_velocity_m_s=a.velocity[:],target_velocity_m_s=b.velocity[:],cm_burned_kg=a.rcs.burned,dsky=c.status()['dsky'])
        samples.append(d)
        if progress:progress(d)
    def keys(text):
        for key in text:
            channel=0o32 if key=='P' else 0o15;value=0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)]
            c.lib.cpu_input(channel,value);advance(.2);c.lib.cpu_input(channel,0o77777 if key=='P' else 0);advance(.1)
        advance(2)
    checks={}
    try:
        advance(2);keys('RV37E00E');c.lib.cpu_input(0o30,0o37777&~0o20400);advance(110)
        c.lib.cpu_input(0o31,0o37777)
        for seq in ('V48E','V24E11101E11111E','P','V24E+23369E+00000E','P','P','V46E'):keys(seq)
        sample('before_approach');initial=a.velocity[:]
        c.lib.cpu_input(0o31,0o37777&~0o100);advance(.8);c.lib.cpu_input(0o31,0o37777);advance(1)
        checks['original_translation']=.08<a.velocity[0]-initial[0]<.18 and a.rcs.burned>0
        sample('approach_command_released')
        for _ in range(45):
            advance(1)
            if joint.phase=='captured' and a.seconds-joint.events[0]['seconds']>=1:joint.command_retract(a.seconds)
            if joint.phase=='hard_docked':break
        sample('hard_dock');checks['physical_hard_dock']=joint.phase=='hard_docked' and all(joint.ring_latches)
        checks['no_contact_envelope_violation']=joint.fault is None
        checks['internal_joint_moment']=maximum_moment<1e-5
        checks['geometry_retracted']=abs(math.dist(a.position,b.position)-5.)<.01
        if joint.phase=='hard_docked':
            joint.release(a.seconds);c.lib.cpu_input(0o31,0o37777&~0o200);advance(1);c.lib.cpu_input(0o31,0o37777);advance(5)
        sample('released')
        checks['original_undocking_translation']=joint.phase=='released' and math.dist(a.position,b.position)>5.3
        checks['finite_propellant']=a.rcs.fuel>0 and b.rcs.burned==0
        checks['unchanged_sources']=all(model_source_identity().get(k)==v for k,v in before.items())
        return dict(passed=all(checks.values()),checks=checks,cm=a.snapshot(),passive_target=b.snapshot(),joint=joint.snapshot(),samples=samples,
                    output_frames=frames,output_sha256=digest.hexdigest(),source_sha256=before,maximum_internal_moment_residual_nm=maximum_moment,
                    orbital_rendezvous_validated=False,historical_flight_validated=False,original_LM_control=False)
    except Exception as e:return dict(passed=False,error=str(e),checks=checks,samples=samples,cm=a.snapshot(),passive_target=b.snapshot(),joint=joint.snapshot())


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    r=run(progress=lambda r:print(json.dumps(r),flush=True));a.output.write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps(dict(passed=r['passed'],checks=r.get('checks'),error=r.get('error'))));raise SystemExit(not r['passed'])
