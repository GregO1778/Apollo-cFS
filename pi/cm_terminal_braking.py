"""Estimated crew translation policy using external relative-navigation observations.

This is not original Apollo rendezvous guidance. Artemis still selects all jets;
this policy only sets THC contacts, in its rolled control frame.
"""
import math,hashlib
from pathlib import Path
from reference_frames import vector,quaternion,inverse,rotate
from csm_rcs_configuration import QUAD_ROLL_RAD
from cm_residual_crew import translation_word


def braking_input(vehicle_velocity, target_velocity, body_to_inertial, deadband=.05):
    vehicle=vector(vehicle_velocity,3,'Vehicle velocity')
    target=vector(target_velocity,3,'Target velocity')
    attitude=quaternion(body_to_inertial)
    if type(deadband) not in (int,float) or not math.isfinite(deadband) or not 0<deadband<=.25:
        raise ValueError('Crew stopping band must be within (0,0.25] m/s')
    correction=rotate(inverse(attitude),[b-a for a,b in zip(vehicle,target)])
    quad=[math.cos(QUAD_ROLL_RAD/2),math.sin(QUAD_ROLL_RAD/2),0.,0.]
    control=rotate(inverse(quad),correction)
    speed=math.dist(vehicle,target)
    # Avoid correcting attitude/display-scale transverse jitter during the main burn.
    # The final stopping band and flight speed gate remain unchanged.
    active_band=max(deadband,min(1.,.02*speed))
    return dict(channel31=translation_word(control,active_band),correction_control_m_s=control,
                active_deadband_m_s=active_band,relative_speed_m_s=speed,
                navigation_basis='Perfect synthetic external velocity observation; not AGC rendezvous guidance')


def execute(computer,vehicle,advance,target_at,progress=None,prepare=None):
    start=vehicle.seconds;fuel=vehicle.rcs.fuel;rows=[];stable=0;error=None;alignment=None;settling=False
    source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    start_state=dict(seconds=start,position_m=vehicle.position[:],velocity_m_s=vehicle.velocity[:],fuel_kg=fuel)
    initial=braking_input(vehicle.velocity,target_at(start)['velocity_m_s'],vehicle.body.attitude)
    try:
        if prepare is not None:
            if computer.status()['dsky']['program']!='00' or vehicle.rcs.fuel<50 or vehicle.fault:raise ValueError('Invalid braking preparation state')
            alignment=prepare()
        while vehicle.seconds-start<1200:
            if vehicle.fault or computer.status().get('failure'):raise ValueError('Braking link or vehicle fault')
            if computer.status()['dsky']['program']!='00':raise ValueError('Crew braking requires P00')
            if vehicle.sps.command:raise ValueError('SPS must remain off during crew braking')
            if vehicle.rcs.fuel<50:raise ValueError('Declared 50 kg RCS reserve reached')
            target=target_at(vehicle.seconds)
            choice=braking_input(vehicle.velocity,target['velocity_m_s'],vehicle.body.attitude)
            # Once within 0.1 m/s, release contacts for a measured coast.
            # Continue measuring: the unchanged final 0.5 m/s gate still applies.
            settling=settling or choice['relative_speed_m_s']<.1
            choice['phase']='settling' if settling else 'trim'
            if settling:choice['channel31']=0o37777
            row=dict(seconds=vehicle.seconds,range_m=math.dist(vehicle.position,target['position_m']),
                     fuel_kg=vehicle.rcs.fuel,vehicle_velocity_m_s=vehicle.velocity[:],
                     target_velocity_m_s=target['velocity_m_s'][:],body_to_inertial=vehicle.body.attitude[:],**choice)
            rows.append(row)
            if progress and (len(rows)%20==1 or choice['relative_speed_m_s']<1):progress(dict(name='crew_braking',**row))
            duration=.2 if choice['relative_speed_m_s']<2 else 1.
            max_flow=sum(j['thrust_n']/(j['isp_s']*9.80665) for j in vehicle.rcs.jets)
            if vehicle.rcs.fuel-50 < max_flow*(duration+1.):raise ValueError('Next pulse and settling could cross declared RCS reserve')
            computer.lib.cpu_input(0o31,choice['channel31'])
            advance(duration)
            stable=stable+1 if choice['channel31']==0o37777 else 0
            if stable>=5:break
        else:raise ValueError('Braking exceeded 1200 second envelope')
    except Exception as exc:error=str(exc)
    finally:computer.lib.cpu_input(0o31,0o37777)
    # Leave thruster decay and feedback in the same continuously coupled plant.
    if error is None:advance(1.)
    target=target_at(vehicle.seconds);speed=math.dist(vehicle.velocity,target['velocity_m_s'])
    checks=dict(velocity_matched=speed<.5,neutral_settled=stable>=5,finite_reserve=vehicle.rcs.fuel>=50,
                propulsion_used=vehicle.rcs.fuel<fuel,sps_off=not vehicle.sps.command,
                healthy=not vehicle.fault and error is None,continuous_epoch=vehicle.seconds>start,
                source_unchanged=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()==source)
    return dict(passed=all(checks.values()),checks=checks,error=error,start_seconds=start,end_seconds=vehicle.seconds,
                start_state=start_state,final_target=target,source_sha256=source,attitude_preparation=alignment,
                initial_relative_speed_m_s=initial['relative_speed_m_s'],final_relative_speed_m_s=speed,
                final_range_m=math.dist(vehicle.position,target['position_m']),fuel_used_kg=fuel-vehicle.rcs.fuel,
                rows=rows,original_guided_rendezvous=False,historical_validation=False,
                scope='Continuous original-engine crew THC braking with perfect external navigation estimate')
