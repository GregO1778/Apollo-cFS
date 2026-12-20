"""Normal-flight startup and physical counter-port delivery acceptance.

Synthetic GMT, liftoff contact, acceleration and zero resolver inputs. This
checks the ORIGINAL normal-flight path, not a Saturn trajectory or calibration.
"""
import argparse
import hashlib
import json
from pathlib import Path
from lvdc_flight_startup import write_flight_profile
from lvda_accelerometers import Accelerometers
from lvda_attitude_commands import AttitudeCommands
from original_runtime import Computer,library_path
from original.telemetry import signed_word
from saturn_sequence_acceptance import STAGE_MASK,FOLDER


def inputs():
    counters=Accelerometers([0]*3,[[0.,0.]]*3)
    for step in range(1500):
        # Explicit bench acceleration in platform axes; this is not a vehicle.
        acceleration=9.79 if step<900 else 10.0
        counters.integrate([[acceleration*.02]*2,[0.,0.],[0.,0.]])
        yield counters.sample(step)


def run(output):
    output=Path(output).resolve();profile=output.with_suffix('.tsv')
    if output.exists() or profile.exists():raise ValueError('Use new evidence paths')
    output.parent.mkdir(parents=True,exist_ok=True)
    app=Path(__file__).resolve().parent
    paths=[Path(__file__),app/'lvdc_flight_startup.py',app/'lvda_accelerometers.py',
           app/'lvda_attitude_commands.py',library_path('lvdc'),FOLDER/'LVDC-AS512.tsv',
           FOLDER/'VARIABLE_LAUNCH_AZIMUTH.lvdc',FOLDER/'PHASE_INITIALIZATION.lvdc']
    def identity():return {str(p.relative_to(app)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    before=identity();info=write_flight_profile(profile,20000.)
    c=Computer('AS512');interface=AttitudeCommands();frames=[];events=[]
    if c.lib.cpu_load(str(profile.with_suffix('')).encode()):raise ValueError('Load failed')
    c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK));c.command(dict(command='wire_enable'))
    for step,samples in enumerate(inputs()):
        for sample in samples:
            if c.lib.cpu_input(sample['port'],sample['value']):raise ValueError('Counter input failed')
        if step==900:c.lib.cpu_input_bit(0o57,25,1)
        c.advance(.02,ceil_boundary=True)
        events.extend(c.command(dict(command='selector_drain'))['events'])
        for frame in c.command(dict(command='wire_drain'))['frames']:
            interface.consume(frame);frames.append(frame)
    def read(sector,address):return c.lib.cpu_memory(2*48+sector*3+2,address)
    diagnostics=dict(flight_mode_indicator=read(0o17,0o24),flight_flag=read(0o17,0o143),
                     status_word=read(0o17,0o271),preflight_window_time_s=signed_word(read(0o5,0o1))/1024,
                     firing_azimuth_degrees=signed_word(read(0o16,0o142))*180/(1<<25),
                     raw_accelerometers=[read(0o13,a) for a in (0o57,0o60,0o61)])
    state=c.status();unchanged=before==identity()
    checks=dict(normal_flight=bool(diagnostics['flight_mode_indicator']&(1<<25)) and diagnostics['flight_flag']!=0,
                preflight_time=abs(diagnostics['preflight_window_time_s']-(20000.-10304.57))<.02,
                azimuth_calculated=0<diagnostics['firing_azimuth_degrees']<180,
                counter_inputs_read=diagnostics['raw_accelerometers'][0]!=0 and diagnostics['raw_accelerometers'][1:]==[0,0],
                no_initialization_halt=diagnostics['status_word']!=(0o330000000>>1),
                original_engine_healthy=state['failure']==0 and state['selector']['fault']==0,
                attitude_outputs=all(v['received'] for v in interface.channels.values()),
                source_unchanged=unchanged)
    report=dict(passed=all(checks.values()),checks=checks,profile=info,diagnostics=diagnostics,
                source_identity=before,frames=frames,events=events,interface=interface.snapshot(),
                computer=state,full_launch_validated=False,physical_vehicle_coupled=False,
                limitation='Normal original program with modern ground bootstrap and synthetic sensor inputs; no controlled vehicle flight')
    output.write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);a=p.parse_args();r=run(a.output)
    print(json.dumps({k:r[k] for k in ('passed','checks','diagnostics')},indent=2));raise SystemExit(0 if r['passed'] else 1)
