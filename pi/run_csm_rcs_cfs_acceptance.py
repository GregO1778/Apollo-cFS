"""Original CM startup outputs -> RCS body -> live LM radar geometry, native/cFS.

This validates startup/interface transport, not original powered CM guidance.
"""
import argparse,json
from pathlib import Path
from original_runtime import Computer
from csm_rcs_vehicle import CsmRcsVehicle
from flight_radar import FlightRadar
from run_lm_reference_clock_cfs_acceptance import run


def plant(config=None):
    p=CsmRcsVehicle(json.loads(Path('scenarios/csm-rcs-interface-bench.json').read_text()) if config is None else config)
    r=FlightRadar(dict(target_position_m=p.position,target_motion='external'))
    return p,r


def observe(p,r):
    p.publish_radar(r)
    return r.readings([999000.,0.,0.],[0.,0.,0.],[1.,0.,0.,0.],1.,p.seconds)


def feedback(p,elapsed,deliver,deliver_counts=None):
    if p.navigation is None:return None
    signals=p.navigation.feedback(p.body.attitude,elapsed)
    for kind,base,positive,negative in (('pipa',0o37,0,2),('cdu',0o32,0o21,0o23)):
        for axis,n in enumerate(signals[kind]):
            if deliver_counts is not None:deliver_counts(base+axis,n,positive,negative)
            else:
                for _ in range(abs(n)):deliver(base+axis,positive if n>0 else negative)
    return signals


def acceptance(computer,config=None):
    native=Computer('Artemis072');native.command(dict(command='wire_enable'))
    expected,radar=plant(config);frames=[];samples=[];sensor_samples=[]
    for _ in range(50):
        native.advance(.02,ceil_boundary=True);rows=native.command(dict(command='wire_drain'))['frames'];frames.extend(rows)
        before=expected.seconds
        expected.propagate(rows,native.lib.cpu_cycles(),float(native.hz))
        def deliver(counter,kind):
            if native.lib.cpu_pulse(counter,kind):raise ValueError('Native CM sensor input rejected')
        sensor_samples.append(feedback(expected,expected.seconds-before,deliver));samples.append(observe(expected,radar))
    bridge=computer.bridge;bridge.command('CM','wire_enable');actual,radar=plant(config);actual_frames=[]
    for n in range(50):
        computer.advance(.02);rows=[]
        for _ in range(10000):
            packet=bridge.command('CM','wire_pop')
            if not packet['wire_available']:break
            rows.append(dict(address=packet['wire_address'],value=packet['wire_value'],cycle=packet['wire_cycle'],sequence=packet['wire_sequence']))
        else:raise ValueError('CM output queue did not drain')
        actual_frames.extend(rows);before=actual.seconds
        actual.propagate(rows,bridge.states['CM']['cycles'],float(native.hz))
        if feedback(actual,actual.seconds-before,lambda counter,kind:bridge.command('CM','pulse',counter,kind))!=sensor_samples[n]:raise ValueError('Native/cFS CM navigation differs')
        current=observe(actual,radar)
        if current!=samples[n]:raise ValueError('Native/cFS CM target radar differs')
        for sample in current:
            address=sample['selection']|(int(sample['good'])<<3)|(int(sample['high_scale'])<<4)
            bridge.command('LM','radar',address,sample['word'])
    if frames!=actual_frames or expected.snapshot()!=actual.snapshot():raise ValueError('Native/cFS CM output or vehicle mismatch')
    return dict(passed=True,matched_frames=len(frames),radar_boundaries=50,vehicle=actual.snapshot(),
                radar=radar.snapshot(),navigation_boundaries=sum(x is not None for x in sensor_samples),original_powered_guidance_validated=False,category_c_complete=False)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('runtime','build','output'):p.add_argument('--'+name,required=True)
    p.add_argument('--vehicle-config',type=Path)
    a=p.parse_args();config=json.loads(a.vehicle_config.read_text()) if a.vehicle_config else None
    r=run(a.runtime,a.output,lambda computer:acceptance(computer,config),'csm_rcs',a.build,prepare=False)
    print(json.dumps(dict(passed=r['passed'],error=r.get('error'),diagnostics=r.get('diagnostics')),indent=2));raise SystemExit(0 if r['passed'] else 1)
