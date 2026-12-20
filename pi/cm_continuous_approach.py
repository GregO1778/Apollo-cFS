"""Continuous original Artemis approach and physical docking.

Ground estimates drive crew P30 loads and translation contacts. The continuous
reference can become a finite passive target or original Luminary-controlled LM.
No historical rendezvous or mission-calibration qualification is implied.
"""
import argparse,copy,json,math,hashlib
from pathlib import Path
from cm_rendezvous_acceptance import run as transfer_run
from cm_sps_braking import execute as sps,attitude_error
from cm_approach_plan import transfer
from cm_terminal_braking import braking_input
from csm_rcs_vehicle import CsmRcsVehicle
from spacecraft_docking import DockingJoint,configuration as joint_configuration
from reference_frames import gimbal_angles
from run_csm_rcs_cfs_acceptance import feedback


def continuation(c,p,advance,keys,wait_display,finish_program,target_at,raw_advance,progress=None,*,active_lm=False,retained_active=None,sphere='earth'):
    if sphere not in ('earth','moon'):raise ValueError('Explicit rendezvous central body required')
    start=p.snapshot();records={};checks={};target=retained_active.target if retained_active else None;joint=retained_active.joint if retained_active else None;active=retained_active;rows=[];original_advance=c.advance
    def log(name,**data):
        if progress:progress(dict(name=name,seconds=p.seconds,**data))
    try:
        def departure_plan(predicted,epoch,mass):
            plan=transfer(predicted,epoch,mass,target_at,p.config,3000.)
            if plan['propellant_kg']>3*(p.sps.fuel-100):raise ValueError('Planned approach exceeds protected SPS inventory')
            return dict(**plan,delta_inertial_m_s=plan['first_delta_m_s'])
        log('approach_start',plant=start)
        records['departure']=sps(c,p,advance,keys,wait_display,finish_program,target_at,progress,planner=departure_plan,match_velocity=False,sphere=sphere)
        checks['departure']=records['departure']['passed']
        if not checks['departure']:raise ValueError('Original departure maneuver failed')
        ignition=records['departure']['finite_burn_plan']['second_ignition_seconds']
        # The heavier preflight return load reserves an earlier crew correction.
        # This is an estimated schedule, not an alteration of arrival or alignment.
        lead=p.config.get('approach_midcourse_lead_s',1200.)
        if type(lead) not in (int,float) or not math.isfinite(lead) or not 1200<=lead<=1800:
            raise ValueError('Midcourse lead must preserve the 900 s alignment reserve')
        records['midcourse_schedule']=dict(lead_s=lead,alignment_reserve_s=900.,basis='Estimated crew schedule for finite initial vehicle inventory')
        while p.seconds<ignition-lead-.02001:
            advance(min(10.,math.floor((ignition-lead-p.seconds)/.02)*.02))
        from cm_approach_midcourse import execute as midcourse
        records['midcourse']=midcourse(c,p,advance,target_at,ignition,progress)
        checks['midcourse']=records['midcourse']['passed']
        while p.seconds<ignition-600-.02001:
            advance(min(10.,math.floor((ignition-600-p.seconds)/.02)*.02))
            if round(p.seconds)%100<10:log('approach_coast',range_m=math.dist(p.position,target_at(p.seconds)['position_m']))
        records['arrival_braking']=sps(c,p,advance,keys,wait_display,finish_program,target_at,progress,sphere=sphere)
        checks['arrival_braking']=records['arrival_braking']['passed']
        if not checks['arrival_braking']:raise ValueError('Original approach braking failed')
        # Prepare a fixed inertial docking attitude via original crew V49.
        for text in ('V48E','V24E11103E11111E','P','P','P'):keys(text)
        current=[round((math.degrees(x)%360)*100)%36000 for x in gimbal_angles(p.body.attitude,p.navigation.stable)]
        desired=[round((math.degrees(x)%360)*100)%36000 for x in gimbal_angles(active.target.attitude,p.navigation.stable,middle_limit_rad=p.navigation.middle_limit_rad)] if retained_active else [0,0,0]
        for waypoint in ([current[0],current[1],0],[current[0],desired[1],0],desired):
            values=[f'+{v:05d}' for v in waypoint]
            for text in ('V49E','V25E'+''.join(v+'E' for v in values),'P','P'):keys(text)
            stable=0
            for _ in range(400):
                advance(1.);err=attitude_error(values,p.body.attitude,p.navigation.stable);rate=math.degrees(math.hypot(*p.body.rate))
                stable=stable+1 if err<.5 and rate<.05 else 0
                if _%30==0:log('docking_attitude',error_deg=err,rate_deg_s=rate)
                if stable>=5:break
            else:raise ValueError('Docking attitude did not settle')
            keys('V34E');advance(1.)
        for text in ('V48E','V24E11102E11111E','P','P','P'):keys(text)
        state=target_at(p.seconds)
        if retained_active is None:
            config=copy.deepcopy(p.config)
            for name in ('sps','navigation'):config.pop(name,None)
            config.update(position_m=state['position_m'],velocity_m_s=state['velocity_m_s'],body_to_inertial=[1.,0.,0.,0.],body_rate_rad_s=[0.,0.,0.],dry_mass_kg=5000.,dry_inertia_kg_m2=[[6000.,0.,0.],[0.,5000.,0.],[0.,0.,6000.]],computer_control_enabled=False,provenance='Finite passive 5000 kg LM surrogate materialized at the unchanged analytic target state; estimated inertia and fixed inertial port attitude, no original LM controller')
            config['rcs']['fuel_kg']=0.
            if active_lm:
                from cm_active_lm_handoff import attach
                active=attach(c,p,state,raw_advance);target=active.target;joint=active.joint
                records['lm_initialization']=dict(source_sha256=active.source_sha256,state=active.initial_state)
            else:
                target=CsmRcsVehicle(config);target.seconds=p.seconds;joint=DockingJoint(joint_configuration())
        records['target_handoff']=dict(seconds=p.seconds,reference=state,physical=target.snapshot(),cm=p.snapshot())
        def coupled(seconds,ceil_boundary=False):
            if active is not None:
                for _ in range(round(seconds/.02)):active.link.step()
                return
            for _ in range(round(seconds/.02)):
                start_time=p.seconds;raw_advance(.02,ceil_boundary=True);frames=c.command(dict(command='wire_drain'))['frames'];end=c.lib.cpu_cycles();hz=float(c.hz)
                # A distant port passing its axial plane is not physical contact.
                # Engage the existing contact model only inside a 20 m COM sphere.
                if math.dist(p.position,target.position)<20. or joint.phase!='open':
                    aa,bb=joint.evaluate(p,target,end/hz-start_time);p.set_external_wrench(*aa);target.set_external_wrench(*bb)
                p.propagate(frames,end,hz)
                while end/hz-target.seconds>1e-12:target.step(min(.02,end/hz-target.seconds))
                def pulse(counter,kind):
                    if c.lib.cpu_pulse(counter,kind):raise ValueError('Approach sensor pulse rejected')
                feedback(p,p.seconds-start_time,pulse)
        c.advance=coupled
        from cm_terminal_approach_policy import desired_velocity
        corridor=False;deadline=p.seconds+2400
        while p.seconds<deadline and joint.phase!='hard_docked':
            if p.rcs.fuel<53 or p.fault or getattr(target,'fault',None):raise ValueError('Approach reserve or physical fault')
            if retained_active:
                from cm_terminal_approach_policy import oriented_velocity
                policy=oriented_velocity(p.position,p.velocity,target.position,target.velocity,target.attitude,corridor,target_rate_body_rad_s=target.rate)
            else:policy=desired_velocity(p.position,p.velocity,target.position,target.velocity,corridor)
            corridor=policy['corridor_acquired'];axial=policy['axial_gap_m'];lateral=policy['lateral_gap_m']
            choice=braking_input(p.velocity,policy['velocity_m_s'],p.body.attitude,deadband=policy['deadband_m_s'])
            if joint.phase!='open':choice['channel31']=0o37777
            c.lib.cpu_input(0o31,choice['channel31']);coupled(policy['step_s'])
            if len(rows)%25==0:log('terminal_approach',axial_m=axial,lateral_m=lateral,speed_m_s=math.dist(p.velocity,target.velocity),fuel_kg=p.rcs.fuel,phase=joint.phase)
            rows.append(dict(seconds=p.seconds,cm_position_m=p.position[:],target_position_m=target.position[:],cm_velocity_m_s=p.velocity[:],target_velocity_m_s=target.velocity[:],channel31=choice['channel31'],phase=joint.phase,fuel_kg=p.rcs.fuel,policy=policy))
            if joint.phase=='captured' and p.seconds-joint.events[0]['seconds']>=1.:joint.command_retract(p.seconds)
        c.lib.cpu_input(0o31,0o37777)
        if joint.phase=='hard_docked':
            settling_start=p.seconds;coupled(10.)
            records['hard_dock_settling']=dict(start_seconds=settling_start,end_seconds=p.seconds,channel31=0o37777,relative_speed_m_s=math.dist(p.velocity,target.velocity))
        checks.update(physical_hard_dock=joint.phase=='hard_docked' and all(joint.ring_latches),healthy=p.fault is None and getattr(target,'fault',None) is None and joint.fault is None and (active is None or active.link.fault is None),rcs_reserve=p.rcs.fuel>=50,target_control=(target.rcs.burned>0 if active is not None else target.rcs.burned==0.),continuous_clock=p.seconds>start['seconds'])
        if active is not None:records['active_lm']=dict(state=active.computer.status(),link=active.link.snapshot())
        return dict(passed=all(checks.values()),checks=checks,start=start,end=p.snapshot(),target=target.snapshot(),joint=joint.snapshot(),records=records,rows=rows,error=None,active_lm=active_lm,historical_validation=False)
    except Exception as exc:
        return dict(passed=False,checks=checks,start=start,end=p.snapshot(),target=target.snapshot() if target else None,joint=joint.snapshot() if joint else None,records=records,rows=rows,error=str(exc),active_lm=active_lm,historical_validation=False)
    finally:
        if active is None or active.link.fault is None:c.lib.cpu_input(0o31,0o37777)
        c.advance=original_advance
        if active is not None and retained_active is None:active.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--active-lm',action='store_true');args=parser.parse_args()
    result=transfer_run(terminal_braking=True,braking_mode='sps',continuation=lambda *a:continuation(*a,active_lm=args.active_lm),progress=lambda row:print(json.dumps(row),flush=True))
    args.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(dict(passed=result['passed'],error=result.get('error'),continuation_error=(result.get('continuation') or {}).get('error'))));raise SystemExit(not result['passed'])
