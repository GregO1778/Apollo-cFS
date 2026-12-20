"""Original AS-512 single-axis control component loops, with explicit synthetic plant.

The unchanged minor loop receives ideal fine resolver words from a rotating
single-axis body. Its ladder output drives a configurable analog FCC and gimbal
lag, returning body rate to the FCC. This is not a staged launch trajectory:
no calibrated ST-124 conversion, longitudinal vehicle or stage dynamics is used.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from lvdc_flight_startup import write_flight_profile
from lvda_resolvers import ideal_inputs
from original_runtime import Computer,library_path
from saturn_stage_control import SaturnStageControl
from saturn_sequence_acceptance import STAGE_MASK,FOLDER


def configuration(axis="pitch"):
    if axis not in ("roll","pitch","yaw"):raise ValueError("Named control axis required")
    index=("roll","pitch","yaw").index(axis)
    actuator=dict(time_constant_s=.01,rate_limit_rad_s=.5,angle_limit_rad=.1,initial_rad=0.,provenance='Synthetic single-axis control rig')
    axes={axis:dict(attitude_gain=2.,rate_gain_s=4.,attitude_sections=[],rate_sections=[]) for axis in ('roll','pitch','yaw')}
    engines=[]
    if axis=='roll':
        for sign in (1.,-1.):
            engines.append(dict(location_body_m=[-1.,sign,0],engine_to_body=[1.,0,0,0],allocation=[[sign,0,0],[0,0,0]],pitch_actuator=actuator,yaw_actuator=actuator))
    else:
        engines=[dict(location_body_m=[-1.,0,0],engine_to_body=[1.,0,0,0],allocation=[[0,1,0] if axis=='pitch' else [0,0,0],[0,0,1] if axis=='yaw' else [0,0,0]],pitch_actuator=actuator,yaw_actuator=actuator)]
    rates=[0.,0.,0.];rates[index]=.003
    return dict(inertia_kg_m2=[[100.,0,0],[0,100.,0],[0,0,100.]],body_to_inertial=[1,0,0,0],body_rate_rad_s=rates,
                fcc=dict(banks={'TEST':axes},initial_bank='TEST',state_on_select='retain',provenance='Explicit synthetic controller; no AS-512 coefficient claim'),
                engines=engines,
                rate_matrix=[[1.,0,0],[0,1.,0],[0,0,1.]],rate_bias_rad_s=[0,0,0],provenance='Fixed-inertia single-axis rig; imposed 100 N total thrust and initial .003 rad/s '+axis+' disturbance')


def exercise(input_word,advance,drain,state,*,feedback=True,axis="pitch"):
    index=("roll","pitch","yaw").index(axis)
    plant=SaturnStageControl(configuration(axis));frames=[];samples=[];input_trace=[]
    def integrate(seconds):
        while seconds-plant.seconds>1e-12:
            dt=min(.02,seconds-plant.seconds)
            ready=all(v['received'] for v in plant.ladder.channels.values())
            # Explicit fixture enable time, unrelated to mission engine ignition.
            plant.step(dt,[(100./len(plant.engines)) if ready and plant.seconds>=2. else 0.]*len(plant.engines))
    for step in range(900):
        angle=2*math.atan2(plant.body.attitude[index+1],plant.body.attitude[0])
        angles=[0.,0.,0.];angles[index]=math.degrees(angle) if feedback else 0.
        values=ideal_inputs(angles)
        for item in values:input_word(item['port'],item['value'])
        input_trace.append(values)
        advance(step+1)
        current=state()
        for frame in drain():
            integrate(frame['cycle']*168/2048000);plant.consume(frame);frames.append(frame)
        integrate(current['cycles']*168/2048000)
        if step%25==24:samples.append(dict(seconds=plant.seconds,angle_rad=2*math.atan2(plant.body.attitude[index+1],plant.body.attitude[0]),rate_rad_s=plant.body.rate[index],
                    ladder_rad=plant.ladder.channels[axis]['radians'],actuators_rad=[[e['pitch'].angle,e['yaw'].angle] for e in plant.engines]))
    if any(abs(plant.body.rate[i])>1e-12 or abs(plant.body.attitude[i+1])>1e-12 for i in range(3) if i!=index):raise ValueError('Rig left its single-axis resolver convention')
    end=plant.snapshot();angle=2*math.atan2(plant.body.attitude[index+1],plant.body.attitude[0])
    return dict(axis=axis,frames=frames,inputs=input_trace,samples=samples,plant=end,final_angle_rad=angle,
                healthy=state()['failure']==0,full_launch_validated=False,calibrated_vehicle=False,
                scope='Original AS-512 single-axis feedback rig; ideal normal-fine resolver, synthetic fixed-inertia plant')


def native(profile,feedback=True,axis="pitch"):
    c=Computer('AS512')
    if c.lib.cpu_load(str(Path(profile).with_suffix('')).encode()):raise ValueError('Load failed')
    c.command(dict(command='selector_enable',powered_stage_mask=STAGE_MASK));c.command(dict(command='wire_enable'))
    def input_word(port,word):
        if c.lib.cpu_input(port,word):raise ValueError('Resolver input rejected')
    def advance(sequence):
        c.advance(.02,ceil_boundary=True);c.command(dict(command='selector_drain'))
        if sequence>=100:
            values=tuple(c.lib.cpu_memory(2*48+0o17*3+2,a) for a in (0o300,0o340))
            if values!=(0o223250152,0o353257152):raise ValueError('Original minor loop left normal fine resolver sequence')
    def drain():return c.command(dict(command='wire_drain'))['frames']
    return exercise(input_word,advance,drain,c.status,feedback=feedback,axis=axis)


def run(output,axis="pitch"):
    output=Path(output);profile=output.with_suffix('.tsv')
    if output.exists() or profile.exists():raise ValueError('New output required')
    output.parent.mkdir(exist_ok=True,parents=True)
    app=Path(__file__).resolve().parent
    paths=[Path(__file__),app/'saturn_fcc.py',app/'saturn_stage_control.py',app/'rigid_body.py',app/'lvdc_flight_startup.py',
           app/'lvda_resolvers.py',app/'lvda_attitude_commands.py',library_path('lvdc'),FOLDER/'LVDC-AS512.tsv']
    def identities():return {str(p.relative_to(app)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    before=identities()
    info=write_flight_profile(profile,20000.)
    result=native(profile,axis=axis);control=native(profile,feedback=False,axis=axis)
    result['without_resolver_feedback']=dict(final_angle_rad=control['final_angle_rad'],samples=control['samples'])
    result['checks']=dict(engine_healthy=result['healthy'],bounded_angle=abs(result['final_angle_rad'])<.002,
                          independent_feedback_effect=abs(result['final_angle_rad'])<abs(control['final_angle_rad'])/3,
                          original_ladder_received=all(v['received'] for v in result['plant']['ladder']['channels'].values()))
    result['source_identity']=before;result['checks']['sources_unchanged']=before==identities()
    result['checks']['native_fine_sequence_preserved']=True
    result['passed']=all(result['checks'].values());result['profile']=info
    result['library_sha256']=hashlib.sha256(library_path('lvdc').read_bytes()).hexdigest()
    output.write_text(json.dumps(result,indent=2)+'\n');return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',required=True);p.add_argument('--axis',choices=('roll','pitch','yaw'),default='pitch');a=p.parse_args()
    r=run(a.output,a.axis);print(json.dumps({k:r[k] for k in ('passed','checks','final_angle_rad','axis')},indent=2));raise SystemExit(not r['passed'])
