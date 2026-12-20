"""Original normal-flight minor-loop resolver tracking and wrap acceptance.

The signal source supplies ideal converted words for the normal fine sequence.
No physical vehicle or calibrated ST-124 multiplexer is claimed by this test.
"""
import argparse
import hashlib
import json
from pathlib import Path
from lvdc_flight_startup import write_flight_profile
from lvda_resolvers import ideal_inputs, COUNTS_PER_PERIOD, FINE_PERIOD_DEGREES
from lvda_attitude_commands import AttitudeCommands
from original_runtime import Computer, library_path
from original.telemetry import signed_word
from saturn_sequence_acceptance import FOLDER, STAGE_MASK


def angles(step):
    t = step/50
    if t < 2: scale = 0.
    elif t < 22: scale = t-2
    elif t < 24: scale = 20.
    elif t < 44: scale = 20.-2*(t-24)
    else: scale = -20.
    return [scale*s for s in (.6, -.5, .4)]


def inputs():
    for step in range(2300):
        yield ideal_inputs(angles(step))


def run(output):
    output=Path(output).resolve();profile=output.with_suffix('.tsv')
    if output.exists() or profile.exists():raise ValueError('Use new evidence paths')
    output.parent.mkdir(parents=True,exist_ok=True)
    app=Path(__file__).resolve().parent
    paths=[Path(__file__),app/'lvda_resolvers.py',app/'lvdc_flight_startup.py',
           app/'lvda_attitude_commands.py',app/'original/telemetry.py',
           library_path('lvdc'),FOLDER/'LVDC-AS512.tsv',
           FOLDER/'MINOR_LOOP.lvdc',FOLDER/'GFP_DATA_PACK.lvdc']
    def identity():return {str(p.relative_to(app)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    before=identity();info=write_flight_profile(profile,20000.)
    c=Computer('AS512');interface=AttitudeCommands();frames=[];events=[];samples=[]
    if c.lib.cpu_load(str(profile.with_suffix('')).encode()):raise ValueError('Load failed')
    c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK))
    c.command(dict(command='wire_enable'))
    def read(sector,address):return c.lib.cpu_memory(2*48+sector*3+2,address)
    # Executed EXM words from the archived PIO pairs. Changed words mean this
    # fine-sequence-only adapter is no longer valid (e.g. backup switching).
    pio_words=(0o223250152,0o353257152)
    largest=[0.,0.,0.];tracking_ok=True
    quantum=FINE_PERIOD_DEGREES/COUNTS_PER_PERIOD
    # Original minor loop is 40 ms; input publication adds at most 20 ms.
    # Include one fine quantization count and two 26-bit pi-radian units.
    budgets=[.06*s+quantum+360/(1<<25) for s in (1.2,1.,.8)]
    for step,values in enumerate(inputs()):
        for item in values:
            if c.lib.cpu_input(item['port'],item['value']):raise ValueError('Resolver input rejected')
        if step==900:c.lib.cpu_input_bit(0o57,25,1)
        c.advance(.02,ceil_boundary=True)
        events.extend(c.command(dict(command='selector_drain'))['events'])
        for frame in c.command(dict(command='wire_drain'))['frames']:
            interface.consume(frame);frames.append(frame)
        if step>=100:
            if tuple(read(0o17,a) for a in (0o300,0o340))!=pio_words:
                raise ValueError('Original minor loop left the supported fine sequence')
            measured=[signed_word(read(0o17,a))*180/(1<<25) for a in (0o135,0o136,0o137)]
            wanted=angles(step);errors=[abs(a-b) for a,b in zip(measured,wanted)]
            largest=[max(a,b) for a,b in zip(largest,errors)]
            tracking_ok &= all(e<=b for e,b in zip(errors,budgets))
            samples.append(dict(step=step+1,input_degrees=wanted,original_degrees=measured,error_degrees=errors))
    state=c.status();unchanged=before==identity()
    checks=dict(three_axis_tracking=tracking_ok,
                original_engine_healthy=state['failure']==0 and state['selector']['fault']==0,
                fine_sequence_preserved=True,
                attitude_outputs=all(v['received'] for v in interface.channels.values()),source_unchanged=unchanged)
    report=dict(passed=all(checks.values()),checks=checks,profile=info,source_identity=before,
                samples=samples,maximum_error_degrees=largest,budget_degrees=budgets,
                frames=frames,events=events,interface=interface.snapshot(),computer=state,
                full_launch_validated=False,physical_vehicle_coupled=False,
                calibrated_multiplexer_verified=False,
                limitation='Ideal normal fine-sequence resolver results; no excitation, conversion delay, backup/failure switching, or vehicle dynamics')
    output.write_text(json.dumps(report,indent=2)+'\n');return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);a=p.parse_args();r=run(a.output)
    print(json.dumps({k:r[k] for k in ('passed','checks','maximum_error_degrees','budget_degrees')},indent=2))
    raise SystemExit(0 if r['passed'] else 1)
