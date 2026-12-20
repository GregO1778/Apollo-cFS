"""Crew-requested original V49 attitude preparation for axial RCS braking."""
import math,hashlib
from pathlib import Path
from reference_frames import vector,quaternion,rotate,multiply,gimbal_angles


def axial_target(velocity,target_velocity,attitude):
    q=quaternion(attitude)
    relative=[a-b for a,b in zip(vector(velocity,3,'Velocity'),vector(target_velocity,3,'Target velocity'))]
    speed=math.hypot(*relative)
    if speed<.5:raise ValueError('Axial preparation requires a significant relative velocity')
    desired=[x/speed for x in relative] # -X jets oppose relative motion.
    current=rotate(q,[1.,0.,0.]);dot=sum(a*b for a,b in zip(current,desired))
    if dot<-.999999:raise ValueError('Ambiguous half-turn attitude request')
    cross=[current[1]*desired[2]-current[2]*desired[1],current[2]*desired[0]-current[0]*desired[2],current[0]*desired[1]-current[1]*desired[0]]
    delta=[1+dot,*cross];norm=math.hypot(*delta);delta=[x/norm for x in delta]
    return quaternion(multiply(delta,q))


def prepare(computer,vehicle,advance,keys,target_at,progress=None):
    source=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    target=axial_target(vehicle.velocity,target_at(vehicle.seconds)['velocity_m_s'],vehicle.body.attitude)
    angles=gimbal_angles(target,vehicle.navigation.stable)
    values=[round((math.degrees(x)%360)*100)%36000 for x in angles]
    start=vehicle.seconds;fuel=vehicle.rcs.fuel
    for text in ('V49E','V25E'+''.join('+'+str(x).zfill(5)+'E' for x in values),'P','P'):keys(text)
    stable=0;rows=[]
    for _ in range(300):
        advance(1.)
        q=vehicle.body.attitude;dot=min(1.,abs(sum(a*b for a,b in zip(q,target))))
        error=math.degrees(2*math.acos(dot));rate=math.degrees(math.hypot(*vehicle.body.rate))
        rows.append(dict(seconds=vehicle.seconds,error_deg=error,rate_deg_s=rate))
        if progress and len(rows)%20==0:progress(dict(name='braking_attitude',**rows[-1]))
        stable=stable+1 if error<1. and rate<.1 else 0
        if stable>=5:break
    else:raise ValueError('Original V49 braking attitude failed to settle')
    keys('V34E');advance(1.)
    if computer.status()['dsky']['program']!='00':raise ValueError('Original V49 did not return to P00')
    if hashlib.sha256(Path(__file__).read_bytes()).hexdigest()!=source:raise ValueError('Attitude preparation source changed during flight')
    return dict(passed=True,source_sha256=source,start_seconds=start,end_seconds=vehicle.seconds,target_body_to_inertial=target,
                actual_body_to_inertial=vehicle.body.attitude[:],requested_gimbal_centidegrees=values,rows=rows,fuel_used_kg=fuel-vehicle.rcs.fuel,
                basis='Estimated crew external-navigation attitude request through original V49; no physical attitude reset')
