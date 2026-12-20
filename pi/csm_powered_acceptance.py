"""Original P51/P27/P30/P40 with a finite SPS/CM plant and live IMU.

Synthetic circular Earth orbit, source SPS parameters, estimated mechanics.
No host erasable writes, scripted actuators, or reference trajectory forcing.
This qualifies this powered maneuver, not historical flight or docking/entry.
"""
import argparse,hashlib,json,math
from pathlib import Path
from original_runtime import Computer
from csm_rcs_vehicle import CsmRcsVehicle
from csm_mass_properties import vehicle as configuration
from run_csm_rcs_cfs_acceptance import feedback
from cm_star_alignment import procedure
from lm_star_alignment import assess as assess_alignment
from agc_p27 import apply_physical_state
from agc_state_units import decode_arithmetic
from csm_sps_configuration import configuration as sps_configuration,provenance
from csm_sps_loads import load
from saturn_navigation_acceptance import model_source_identity

def run(computer=None,progress=None):
 c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'))
 config=configuration()
 config.update(position_m=[0.,0.,-6678166.],velocity_m_s=[math.sqrt(3.986032e14/6678166.),0.,0.],mu_m3_s2=3.986032e14,radius_m=6378166.)
 p=CsmRcsVehicle(config);raw_advance=c.advance;trace=[];checks={};transitions=[];power_start=None;power_stop=None;peak_rate=0.;pulse_start=None;pulse_stop=None
 frames=0;digest=hashlib.sha256();before=model_source_identity();loads=None
 def advance(t,ceil_boundary=False):
  nonlocal frames,power_start,power_stop,peak_rate,pulse_start,pulse_stop
  count=round(t/.02)
  if abs(count*.02-t)>1e-7:raise ValueError('20 ms physical coupling required')
  for _ in range(count):
   start=p.seconds;old=p.sps.command;raw_advance(.02,ceil_boundary=True)
   rows=c.command(dict(command='wire_drain'))['frames'];frames+=len(rows)
   for row in rows:digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
   p.propagate(rows,c.lib.cpu_cycles(),float(c.hz))
   def deliver(counter,kind):
    if c.lib.cpu_pulse(counter,kind):raise ValueError('CM sensor pulse rejected')
   feedback(p,p.seconds-start,deliver)
   if old!=p.sps.command:
    transitions.append(dict(seconds=p.seconds,engine_on=p.sps.command,fuel_kg=p.sps.fuel,oxidizer_kg=p.sps.oxidizer))
    if p.sps.command:power_start=p.seconds;pulse_start=p.sps.tvc.pulses[:]
    else:power_stop=p.seconds;pulse_stop=p.sps.tvc.pulses[:]
   if p.sps.command:
    peak_rate=max(peak_rate,math.hypot(*p.body.rate))
    if min(p.sps.fuel,p.sps.oxidizer)<=0:raise ValueError('SPS exhausted before original cutoff')
 c.advance=advance
 def keys(text):
  for key in text:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO'}.get(key,key)))
  advance(2)
 def sample(name):
  s=c.status();row=dict(name=name,seconds=p.seconds,dsky=s['dsky'],reference_valid=s['pgns_initialization']['reference_matrix_valid'],
   sps_burned=p.sps.burned,rcs_burned=p.rcs.burned,rate=p.body.rate[:],channel12=p.navigation.channel12,tvc_pulses=p.sps.tvc.pulses[:])
  trace.append(row)
  if progress:progress(row)
 def register(s):
  if len(s)!=6 or s[0] not in '+-' or not s[1:].isdigit():raise ValueError('Expected signed N40 numeric register')
  return int(s)/10*.3048
 try:
  proc=procedure();t=0
  for event in proc['events']:
   advance(event['at']-t);t=event['at']
   if event['action']=='input':c.lib.cpu_input(event['address'],event['value'])
   else:
    n=event['value']
    for _ in range(abs(n)):
     if c.lib.cpu_pulse(event['address'],1 if n>=0 else 3):raise ValueError('Optics pulse rejected')
  advance(proc['duration']-t);sample('P51')
  alignment=assess_alignment(dict(passed=True,final_computers={'CM':{'state':c.status()}}),'CM')
  checks['original_alignment']=bool(c.status()['pgns_initialization']['reference_matrix_valid']) and alignment['passed']
  if not checks['original_alignment']:raise ValueError('Original P51 matrix does not match the optical fixture')
  loads=load(c);checks['verified_P27_SPS_parameters']=loads['passed'];sample('SPS_parameters_loaded')
  c.lib.cpu_input(0o31,0o37777)
  for seq in ('V48E','V24E11101E11111E','P','V24E+27924E+00000E','P','P','V46E'):keys(seq)
  now=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
  state_load=apply_physical_state(c,'CSM',p.position[:],p.velocity[:],now,'earth');checks['original_state_load']=state_load['passed'];sample('state_loaded')
  keys('V37E30E');keys('V25E+00000E+00015E+00000E');keys('P')
  keys('V25E+05000E+00000E+00000E');keys('P');advance(10);keys('P');keys('P')
  keys('V37E40E');advance(10);sample('P40')
  for _ in range(4):keys('P');advance(5)
  accepted=False;ignition_authorized=False
  for i in range(100):
   advance(10);s=c.status()['dsky']
   if i%6==0 or s['verb']=='99' or p.sps.command:sample('flight')
   if s['verb']=='50' and s['noun']=='18' and not accepted:
    keys('E');accepted=True;sample('attitude_accepted')
   if s['verb']=='50' and s['noun']=='25' and s['registers'][0].strip()=='00204':keys('P');sample('gimbal_test')
   if s['verb']=='99':
    if ignition_authorized:raise ValueError('Unexpected repeated ignition authorization')
    keys('P');ignition_authorized=True
   if power_stop is not None:
    advance(10);sample('settled_cutoff');break
  final=c.status();d=final['dsky'];residual=register(d['registers'][1]);delivered=register(d['registers'][2])
  checks.update(original_P40_cutoff=d['program']=='40' and d['verb']=='16' and d['noun']=='40' and power_start is not None and power_stop is not None and not p.sps.command,
   powered_TVC_corrections=pulse_start is not None and pulse_stop is not None and sum(b-a for a,b in zip(pulse_start,pulse_stop))>5,
   bounded_powered_rates=peak_rate<math.radians(1),
   finite_reserves=min(p.sps.fuel,p.sps.oxidizer)>100,
   target_delta_velocity=abs(residual)<1.0 and abs(delivered-152.4)<1.0,
   mass_conserved=abs(p.sps.mass+p.sps.burned-1800.)<1e-6,
   healthy=not p.fault and not final.get('failure'),
   model_sources_unchanged=all(model_source_identity().get(k)==v for k,v in before.items()))
  return dict(passed=all(checks.values()),checks=checks,samples=trace,plant=p.snapshot(),state=final,transitions=transitions,
   output_frames=frames,output_sha256=digest.hexdigest(),loads=loads,source_sha256=before,sps_provenance=provenance(),
   measurements=dict(residual_m_s=residual,delivered_m_s=delivered,peak_powered_rate_rad_s=peak_rate,powered_tvc_pulses=[b-a for a,b in zip(pulse_start,pulse_stop)] if pulse_start and pulse_stop else None),
   historical_flight_validated=False,complete_csm_modeled=False)
 except Exception as error:
  return dict(passed=False,error=str(error),checks=checks,samples=trace,plant=p.snapshot(),state=c.status(),transitions=transitions,loads=loads,source_sha256=before)
 finally:c.advance=raw_advance

if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);args=a.parse_args()
 r=run(progress=lambda row:print(json.dumps(row),flush=True));args.output.write_text(json.dumps(r,indent=2)+'\n')
 print(json.dumps(dict(passed=r['passed'],checks=r.get('checks'),error=r.get('error'))));raise SystemExit(not r['passed'])
