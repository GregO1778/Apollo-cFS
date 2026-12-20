"""Original Luminary V49 attitude-control acceptance with nominal MIT geometry.

This executes the archived flight rope, feeds physical CDU pulses, and measures
settling. It is a rigid attitude bench, not powered descent or Apollo 17 calibration.
"""
import argparse, hashlib, json, math
from pathlib import Path
from original_runtime import Computer
from lm_star_alignment import procedure
from lm_control_data import verify_source, mass_properties, timed_rcs_configuration
from rcs_actuators import RcsActuators
from rigid_body import RigidBody
from reference_frames import gimbal_angles, multiply, inverse, advance as rotate_attitude
from spacecraft_controls import contact_events
from p27_inputs import KEYS



def control_error(attitude, targets_degrees, coefficients):
 """Body rotation error resolved into the flight DAP's P/U/V axes.

 ROT-TOUV in Q,R-AXES_RCS_AUTOPILOT uses the current COEFFQ and
 COEFFR; its 0.3 degree deadband is not a per-Euler-angle bound.
 """
 target=[1.,0.,0.,0.]
 for axis in (1,2,0):
  rate=[0.,0.,0.];rate[axis]=math.radians(targets_degrees[axis])
  target=multiply(target,rotate_attitude([1.,0.,0.,0.],rate,1.))
 error=multiply(inverse(attitude),target)
 if error[0]<0:error=[-x for x in error]
 norm=math.hypot(*error[1:])
 factor=math.degrees(2*math.atan2(norm,error[0]))/norm if norm else 0.
 p,q,r=[x*factor for x in error[1:]]
 cq,cr=coefficients
 return [p,cq*q+cr*r,-cq*q+cr*r]


def run(axis=0, target_degrees=10., step_seconds=.005, stage='descent'):
 if type(axis) is not int or axis not in (0,1,2):raise ValueError('Axis 0,1,2 required')
 if type(target_degrees) not in (int,float) or not math.isfinite(target_degrees) or not .5<=abs(target_degrees)<=20:
  raise ValueError('Nonzero maneuver target between 0.5 and 20 degrees required')
 if type(step_seconds) not in (int,float) or not .0001<=step_seconds<=.005:raise ValueError('Step must be 0.1 to 5 ms')
 source=verify_source();props=mass_properties(stage,1.)
 c=Computer('Luminary210');c.command(dict(command='wire_enable'))
 model=None;actuators=None;counts=[0,0,0];elapsed=0.;edges=0;trace=[]
 def advance(seconds):
  nonlocal elapsed,edges
  remaining=seconds
  while remaining>1e-9:
   dt=min(remaining,step_seconds if model else .1)
   start=c.lib.cpu_cycles();before=c.status();c.advance(dt);end=c.lib.cpu_cycles()
   frames=c.command(dict(command='wire_drain'))['frames']
   if model:
    # Split on every actual channel write, preserving sub-sample jet pulses.
    cursor=start;words=[before['channel5'],before['channel6']]
    def propagate(until):
     nonlocal cursor,elapsed
     duration=(until-cursor)/float(c.hz)
     if duration>0:
      result=actuators.step(duration,*words,True)
      model.step(duration,result['torque_body_nm']);elapsed+=duration
     cursor=until
    for event in frames:
     if event['address'] not in (5,6):continue
     if not cursor<=event['cycle']<=end:raise ValueError('RCS event outside integration boundary')
     propagate(event['cycle']);words[event['address']-5]=event['value'];edges+=1
    propagate(end)
    angles=gimbal_angles(model.attitude,[1,0,0,0])
    for j,angle in enumerate(angles):
     desired=math.trunc(angle/(2*math.pi/32768));delta=(desired-counts[j]+16384)%32768-16384
     if abs(delta)>math.ceil(6400*(end-start)/float(c.hz)):raise ValueError('CDU feedback exceeds fast hardware pulse rate')
     for _ in range(abs(delta)):
      if c.lib.cpu_pulse(0o32+j,0o21 if delta>0 else 0o23):raise ValueError('CDU pulse rejected')
     counts[j]=desired
   remaining-=dt
 def keys(text):
  for key in text:
   channel=0o32 if key=='P' else 0o15
   value=0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)]
   c.lib.cpu_input(channel,value);advance(.2)
   c.lib.cpu_input(channel,0o77777 if key=='P' else 0);advance(.1)
  advance(2)
 schedule=procedure();now=0
 for event in schedule['events']:
  advance(event['at']-now);c.lib.cpu_input(event['address'],event['value']);now=event['at']
 advance(schedule['duration']-now)
 if c.status()['pgns_initialization']['reference_matrix_valid']!=1:raise ValueError('Original P51 failed')
 # Original R03 mass acceptance computes DAP acceleration and inertia estimates.
 mass_lb=round(props['mass_kg']/0.45359237)
 for seq in ['V48E',f'V21E{1 if stage=="ascent" else 2}0102E','P',f'V21E+{mass_lb:05d}E','P']:
  keys(seq)
 if stage=='descent':keys('V34E') # No trim request; engine remains off.
 for event in contact_events(0,dict(pgns_controls_lm=True,attitude_auto=True)):
  c.lib.cpu_input_bit(event['address']&511,event['address']>>9,event['value'])
 model=RigidBody(props['inertia_kg_m2'],[1,0,0,0],[0,0,0])
 actuators=RcsActuators(timed_rcs_configuration(props['com_station_m'],stage=='descent'))
 targets=[0.,0.,0.];targets[axis]=target_degrees
 for seq in ['V49E','V25E'+''.join(f'{round(v*100):+06d}E' for v in targets),'P','P']:
  keys(seq)
 for i in range(90):
  advance(1)
  angles=[math.degrees(v) for v in gimbal_angles(model.attitude,[1,0,0,0])]
  coefficients=[]
  for address in (0o226,0o227):
   word=c.lib.cpu_memory(6,address)
   coefficients.append((-(word^0o77777) if word&0o40000 else word)/16384)
  trace.append(dict(seconds=elapsed,angles_deg=angles,rate_deg_s=[math.degrees(v) for v in model.rate],
                    control_error_puv_deg=control_error(model.attitude,targets,coefficients),control_coefficients=coefficients))
 # Quantized CDU counts are independently compared with continuous geometry.
 advance(.02)
 actual=[c.lib.cpu_memory(0,0o32+j) for j in range(3)]
 counter_match=actual==[v%32768 for v in counts]
 # AOSTASK sets drift COASTDB=DB+FLAT; TJET_LAW's coast capture
 # region is wider than DB. Read the original computed values rather than
 # mistaking a Euler-angle threshold for the controller's capture envelope.
 deadband=c.lib.cpu_memory(2,0o343)*45/16384
 flat=c.lib.cpu_memory(6,0o154)*45/16384
 angle_limit=deadband+flat+2*360/32768
 # TJET_LAW explicitly seeks a minimum-impulse limit cycle in drift.
 # Measure residual drift over the hold window; retain pulse-induced peak
 # rates separately instead of rejecting an otherwise bounded limit cycle.
 hold=trace[-20:]
 mean_rates=[sum(row['rate_deg_s'][axis] for row in hold)/len(hold) for axis in range(3)]
 peak_rates=[max(abs(row['rate_deg_s'][axis]) for row in hold) for axis in range(3)]
 settled=all(max(abs(v) for v in row['control_error_puv_deg'])<angle_limit for row in hold) and max(abs(v) for v in mean_rates)<.08
 result=dict(passed=settled and counter_match and edges>0 and actuators.burned>0,
  scope='Original V49 closed-loop rigid attitude maneuver',axis=axis,stage=stage,target_deg=targets,
  step_seconds=step_seconds,source_sha256=source,
  image_sha256=hashlib.sha256((Path(__file__).parent/'original/programs/Luminary210/Luminary210.bin').read_bytes()).hexdigest(),
  hold_mean_body_rate_deg_s=mean_rates,hold_peak_body_rate_deg_s=peak_rates,
  output_writes_integrated=edges,cdus_match=counter_match,cdus=actual,
  propellant_burned_kg=actuators.burned,final_display=c.status()['dsky'],trace=trace,
  tolerances=dict(control_axes='P/U/V',angle_deg=angle_limit,flight_deadband_deg=deadband,flight_coast_extension_deg=flat,criterion='Drift capture within DB+FLAT; not a guarantee of instantaneous narrow-deadband containment',quantization_margin_deg=2*360/32768,mean_drift_rate_deg_s=.08,rate_measure='signed mean over hold window; original minimum-impulse limit cycle permitted',settled_duration_s=20),
  limitations=['1968 nominal mass/geometry, not Apollo 17 calibration','fixed inertia during small RCS consumption',
               'no translation in this bench',
               'synthetic P51 optical alignment and crew-selected maneuver'],
  powered_flight_validated=False,apollo17_calibrated=False)
 return result

if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--axis',type=int,default=0)
 p.add_argument('--target',type=float,default=10);p.add_argument('--step',type=float,default=.005)
 p.add_argument('--stage',choices=('descent','ascent'),default='descent');p.add_argument('--output',type=Path,required=True)
 a=p.parse_args();r=run(a.axis,a.target,a.step,a.stage);a.output.write_text(json.dumps(r,indent=2)+'\n')
 print(json.dumps({k:v for k,v in r.items() if k!='trace'}));raise SystemExit(0 if r['passed'] else 1)
