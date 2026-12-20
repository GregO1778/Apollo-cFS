"""Original Luminary V41/N20 through bounded physical coarse servo/CDU feedback.

Servo response is an engineering estimate; this is not historical calibration.
Only crew keys, input contacts and physical sensor pulses are supplied.
"""
import argparse,json,math,hashlib
from pathlib import Path
from lm_flight_coupling import PhysicalLmCoupling
from lunar_environment import LunarEnvironment
from reference_frames import gimbal_angles

def run(c, *, recovery=False):
    if c.lib.cpu_cycles()!=0:raise ValueError('Fresh Luminary required')
    c.command(dict(command='wire_enable'));raw=c.advance;original=c.command
    digest=hashlib.sha256();count=0
    def command(request):
        nonlocal count
        result=original(request)
        if request['command']=='wire_drain':
            for f in result['frames']:
                digest.update((json.dumps(f,sort_keys=True,separators=(',',':'))+'\n').encode());count+=1
        return result
    c.command=command
    def idle(seconds,ceil_boundary=False):
        while seconds>1e-8:
            dt=min(.02,seconds);raw(dt,ceil_boundary=True);command(dict(command='wire_drain'));seconds-=dt
    c.advance=idle
    def keys(text):
        for k in text:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(k,k)))
    cases=[]
    try:
        c.lib.cpu_input(0o30,0o37777&~0o20400);idle(120);keys('RV37E00E')
        model=LunarEnvironment(dict(imu_coarse_servo=dict(rate_rad_s=.2,lag_s=.05,
            provenance='Estimated 0.2 rad/s and 50 ms lag; original pulse scale from Luminary IMU_MODE_SWITCHING_ROUTINES SHIFT RIGHT 2')))
        model.elapsed=c.lib.cpu_cycles()/float(c.hz)
        link=PhysicalLmCoupling(c,model,advance=lambda dt,ceil_boundary=False:raw(dt,ceil_boundary=True),step_seconds=.02)
        c.advance=link.advance
        recovery_evidence=None
        if recovery:
            keys('V41N20E')
            for angle in (10,0,0):keys('+'+f'{angle*100:05d}'+'E')
            c.advance(.2)
            before=model.imu_coarse_servo.snapshot();platform=model.stable[:]
            model.imu_coarse_servo.set_hardware(powered=False)
            c.advance(1.)
            isolated=model.imu_coarse_servo.snapshot()
            frozen=model.stable==platform
            model.imu_coarse_servo.set_hardware(powered=True)
            restored=model.imu_coarse_servo.snapshot()
            recovery_evidence=dict(before=before,isolated=isolated,restored=restored,
                platform_held=frozen,computer_cycles=c.lib.cpu_cycles(),
                passed=frozen and not any(isolated['residual_error_rad']) and
                       not any(restored['residual_error_rad']) and
                       isolated['powered'] is False and restored['powered'] is True,
                scope='Coarse servo supply failure while computer continues; separate from computer reset')
            # A fresh crew coarse-alignment request must establish enable and demand.
        for target in ((10,0,0),(0,10,0),(0,0,10),(0,0,0)):
            before=model.imu_coarse_servo.commanded[:]
            keys('V41N20E')
            for angle in target:keys('+'+f'{angle*100:05d}'+'E')
            c.advance(8)
            angles=[math.degrees(a) for a in gimbal_angles(model.attitude,model.stable)]
            measured=c.status()['sensors']['cdu'];expected=[math.trunc(math.radians(a)/(2*math.pi/32768))%32768 for a in angles]
            cases.append(dict(target_deg=target,actual_deg=angles,cdu=measured,expected_cdu=expected,
                command_delta=[a-b for a,b in zip(model.imu_coarse_servo.commanded,before)],
                passed=max(abs(a-b) for a,b in zip(angles,target))<2 and measured==expected))
        return dict(passed=all(x['passed'] for x in cases) and all(sum(abs(x) for x in row['command_delta'])>10 for row in cases) and (recovery_evidence is None or recovery_evidence['passed']),
            **({'recovery':recovery_evidence} if recovery_evidence is not None else {}),
            cases=cases,servo=model.imu_coarse_servo.snapshot(),platform=model.stable,
            output_frames=count,output_sha256=digest.hexdigest(),boundaries=link.boundaries,
            original_program='Luminary210 V41/N20',physical_calibration_validated=False,historical_trajectory_validated=False)
    finally:c.advance=raw;c.command=original

if __name__=='__main__':
    from original_runtime import Computer
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=run(Computer('Luminary210'));a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result));raise SystemExit(not result['passed'])
