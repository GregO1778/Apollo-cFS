"""Original V42 commands through timed gyro outputs, platform and CDU feedback.

This is an ideal nominal torquer acceptance, not an Apollo 17 servo calibration.
No flight memory, flags, program counter or image words are patched.
"""
import json
import math
from pathlib import Path
from lm_flight_coupling import PhysicalLmCoupling
from lunar_environment import LunarEnvironment
from reference_frames import gimbal_angles


def run(c, response=None):
    if c.lib.cpu_cycles()!=0:raise ValueError('Fresh Luminary required')
    c.command(dict(command='wire_enable'))
    original_advance=c.advance;original_command=c.command;frames=[]
    def command(request):
        result=original_command(request)
        if request['command']=='wire_drain':
            frames.extend(f.copy() for f in result['frames'] if f['address']==0o177)
        return result
    c.command=command
    def idle(seconds,ceil_boundary=False):
        while seconds>1e-8:
            dt=min(.1,seconds);original_advance(dt,ceil_boundary=True)
            c.command(dict(command='wire_drain'));seconds-=dt
    c.advance=idle
    def keys(text):
        for k in text:c.command(dict(command='key',key={'V':'VERB','E':'ENTER','R':'RSET'}.get(k,k)))
    try:
        c.lib.cpu_input(0o30,0o37777 & ~0o20400)
        idle(120);keys('RV37E00E')
        torquer_config=dict(radians_per_pulse=[2*math.pi/2**21]*3,
            provenance='Luminary IMUPULSE minimum 16 pulses = .25 CDU count; source interface scale, not instrument calibration')
        if response is not None:torquer_config['response']=response
        model=LunarEnvironment(dict(imu_fine_torquer=torquer_config))
        def raw(dt,ceil_boundary=False):original_advance(dt,ceil_boundary=True)
        coupling=PhysicalLmCoupling(c,model,advance=raw,step_seconds=.02)
        c.advance=coupling.advance
        cases=[]
        for sign in (1,-1):
            for axis in range(3):
                before=model.imu_fine_torquer.pulses[:];before_platform=model.stable[:]
                keys('V42E')
                for a in range(3):keys(('+00100E' if sign>0 else '-00100E') if a==axis else '+00000E')
                c.advance(3)
                settling=0.
                if response is not None:
                    # Bound derives from the whole commanded angle plus two
                    # pulse quanta: saturated travel plus exponential tail.
                    initial_bound=math.radians(.1)+2*model.imu_fine_torquer.quantum[axis]
                    limit=initial_bound/response['maximum_rate_rad_s']+response['lag_s']*math.log(initial_bound/1e-10)
                    maximum_steps=math.ceil(limit/.02)
                    for _ in range(maximum_steps):
                        if math.hypot(*model.imu_fine_torquer.pending)<1e-10:break
                        c.advance(.02);settling+=.02
                delta=[v-b for v,b in zip(model.imu_fine_torquer.pulses,before)]
                angles=gimbal_angles(model.attitude,model.stable)
                expected_counts=[math.trunc(a/(2*math.pi/32768))%32768 for a in angles]
                actual=c.status()['sensors']['cdu']
                # N93 input is .001 degree. Quantization leaves less than one
                # fine pulse; the original routine also sends cancelling pairs.
                error=delta[axis]*2*math.pi/2**21-sign*math.radians(.1)
                passed=(all(delta[a]==0 for a in range(3) if a!=axis)
                        and abs(error)<2*math.pi/2**21 and actual==expected_counts
                        and c.status()['dsky']['verb']=='42')
                # Independent one-axis quaternion product, using the crew's
                # requested angle rather than the model's delivered pulse count.
                w,x,y,z=before_platform;u=math.cos(sign*math.radians(.1)/2);v=math.sin(sign*math.radians(.1)/2)
                expected_platform=([w*u-x*v,w*v+x*u,y*u+z*v,z*u-y*v] if axis==0 else [w*u-y*v,x*u-z*v,w*v+y*u,z*u+x*v] if axis==1 else [w*u-z*v,x*u+y*v,y*u-x*v,w*v+z*u])
                platform_error=2*min(math.dist(model.stable,expected_platform),math.dist(model.stable,[-q for q in expected_platform]))
                pending=math.hypot(*model.imu_fine_torquer.pending)
                passed=passed and platform_error<2*math.pi/2**21 and pending<1e-10
                cases.append(dict(axis=axis,sign=sign,delta_pulses=delta,error_rad=error,
                                  cdu=actual,expected_cdu=expected_counts,platform_error_rad=platform_error,pending_angle_rad=pending,settling_seconds=settling,passed=passed))
        timing=all((f['value']&0o3777)==1 and f['cycle']*3//80!=(f['cycle']-1)*3//80 for f in frames)
        ordered=all(a['cycle']<b['cycle'] for a,b in zip(frames,frames[1:]))
        return dict(passed=all(x['passed'] for x in cases) and timing and ordered,cases=cases,
                    pulse_clock_verified=timing,pulses_strictly_ordered=ordered,gyro_frames=frames,
                    platform=model.stable,torquer=model.imu_fine_torquer.snapshot(),
                    original_program='Luminary210 V42/N93',physical_calibration_validated=False,
                    historical_trajectory_validated=False)
    finally:
        c.advance=original_advance;c.command=original_command


if __name__=='__main__':
    import argparse
    from original_runtime import Computer
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise ValueError('Use a new evidence path')
    result=run(Computer('Luminary210'));a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='gyro_frames'},indent=2))
    raise SystemExit(0 if result['passed'] else 1)
