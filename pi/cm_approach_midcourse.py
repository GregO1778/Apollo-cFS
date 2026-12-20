"""Estimated crew midcourse correction from fresh external navigation.

Re-shoots the remaining two-impulse endpoint after each original THC pulse.
This is synthetic ground/crew support, not original automatic guidance.
"""
import math
from cm_approach_plan import transfer
from cm_terminal_braking import braking_input


def execute(computer,vehicle,advance,target_at,arrival_ignition,progress=None):
    rows=[];start=vehicle.snapshot();stable=0
    try:
        while arrival_ignition-vehicle.seconds>=900.:
            if vehicle.rcs.fuel<50 or vehicle.fault or vehicle.sps.command:raise ValueError('Invalid correction propulsion state')
            if computer.status()['dsky']['program']!='00':raise ValueError('Midcourse correction requires P00')
            plan=transfer(dict(position_m=vehicle.position[:],velocity_m_s=vehicle.velocity[:]),vehicle.seconds,
                          vehicle.snapshot()['mass_kg'],target_at,vehicle.config,arrival_ignition-vehicle.seconds)
            delta=plan['first_delta_m_s'];magnitude=math.hypot(*delta)
            choice=braking_input(vehicle.velocity,[v+d for v,d in zip(vehicle.velocity,delta)],vehicle.body.attitude,deadband=.02)
            stable=stable+1 if magnitude<.05 else 0
            if magnitude<.05:choice['channel31']=0o37777
            duration=.2 if .05<=magnitude<.5 else 1.
            row=dict(duration_s=duration,seconds=vehicle.seconds,delta_m_s=delta,required_delta_m_s=magnitude,channel31=choice['channel31'],fuel_kg=vehicle.rcs.fuel,position_m=vehicle.position[:],velocity_m_s=vehicle.velocity[:])
            rows.append(row)
            if progress and len(rows)%10==1:progress(dict(name='approach_midcourse',**row))
            computer.lib.cpu_input(0o31,choice['channel31']);advance(duration)
            if stable>=5:break
        else:raise ValueError('Midcourse correction exhausted its pre-alignment time window')
    finally:computer.lib.cpu_input(0o31,0o37777)
    return dict(passed=True,start=start,end=vehicle.snapshot(),rows=rows,arrival_ignition_seconds=arrival_ignition,
                scope='Repeated perfect external-navigation estimate through original crew THC contacts; no state assignment')
