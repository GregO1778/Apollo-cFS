"""Crew-operated original Artemis translation, attitude and coarse-align bench.

No flight memory writes, synthetic jet commands, guidance targets or trajectory
forcing. Vehicle dimensions/performance are explicit engineering estimates.
This qualifies the selected controls, not historical rendezvous or SPS guidance.
"""
import argparse,json,math,hashlib
from pathlib import Path
from original_runtime import Computer
from csm_rcs_vehicle import CsmRcsVehicle
from csm_rcs_configuration import service_module_jets,provenance
from run_csm_rcs_cfs_acceptance import feedback
from p27_inputs import KEYS
from reference_frames import gimbal_angles

ROOT=Path(__file__).resolve().parent

def configuration():
 c=json.loads((ROOT/'scenarios/csm-sps-coarse-interface-bench.json').read_text());c.pop('sps')
 c.update(dry_mass_kg=10000.,dry_inertia_kg_m2=[[20000,0,0],[0,60000,0],[0,0,60000]])
 c['rcs'].update(fuel_kg=600.,jets=service_module_jets(2.,0.,444.822,290.,.01))
 c['provenance']='Estimated 10,600 kg CM/SM control bench, ideal mounts and source quad roll; no historical trajectory initialization'
 return c

def run(computer=None,progress=None):
 c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'));p=CsmRcsVehicle(configuration());samples=[];frames=0;digest=hashlib.sha256()
 def advance(duration):
  nonlocal frames
  count=round(duration/.02)
  if abs(count*.02-duration)>1e-8:raise ValueError('20 ms bench interval required')
  for _ in range(count):
   before=p.seconds;c.advance(.02,ceil_boundary=True);rows=c.command(dict(command='wire_drain'))['frames'];frames+=len(rows)
   for row in rows:digest.update((json.dumps(row,sort_keys=True,separators=(',',':'))+'\n').encode())
   p.propagate(rows,c.lib.cpu_cycles(),float(c.hz))
   def deliver(counter,kind):
    if c.lib.cpu_pulse(counter,kind):raise ValueError('CM sensor input rejected')
   feedback(p,p.seconds-before,deliver)
 def sample(name):
  row=dict(name=name,seconds=p.seconds,dsky=c.status()['dsky'],angles_deg=[math.degrees(a) for a in gimbal_angles(p.body.attitude,p.navigation.stable)],
           rates_deg_s=[math.degrees(a) for a in p.body.rate],velocity_m_s=p.velocity[:],burned_kg=p.rcs.burned)
  samples.append(row)
  if progress:progress(row)
  return row
 def keys(text):
  for key in text:
   channel=0o32 if key=='P' else 0o15;value=0o57777 if key=='P' else KEYS[{'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET'}.get(key,key)]
   c.lib.cpu_input(channel,value);advance(.2);c.lib.cpu_input(channel,0o77777 if key=='P' else 0);advance(.1)
  advance(2)
 checks={}
 try:
  advance(2);keys('RV37E00E');c.lib.cpu_input(0o30,0o37777&~0o20400);advance(110);sample('imu_warm')
  c.lib.cpu_input(0o31,0o37777) # CMC selected, AUTO, all hand controllers neutral.
  for seq in ('V48E','V24E11101E11111E','P','V24E+23369E+00000E','P','P','V46E'):keys(seq)
  start=p.velocity[:];c.lib.cpu_input(0o31,0o37777&~0o100);advance(3);sample('positive_x_thrust')
  c.lib.cpu_input(0o31,0o37777);advance(3);translation=sample('translation_released')
  checks['original_translation']=.4<p.velocity[0]-start[0]<.6 and 1<p.rcs.burned<3 and max(abs(x) for x in p.body.rate)<1e-6
  for seq in ('V49E','V25E+01000E+00000E+00000E','P','P'):keys(seq)
  for _ in range(6):advance(30);sample('roll_maneuver')
  # Narrow DAP band: 46 CDU counts (~0.505 deg), with quantization margin.
  roll=samples[-1];checks['original_roll_settled']=abs(roll['angles_deg'][0]-10)<.6 and max(abs(x) for x in roll['rates_deg_s'])<.1
  keys('V34E');keys('V41N20E');keys('+00000E+00000E+00000E');advance(2);aligned=sample('coarse_zero')
  # Original CHKCORS acceptance is two degrees; no requirement to hold
  # inertial body motion at zero after the coarse pulse train has finished.
  checks['original_coarse_alignment']=max(abs(x) for x in aligned['angles_deg'])<2.0 and sum(abs(n) for n in p.navigation.coarse.commanded)>10
  keys('V42E');keys('+00000E+00000E+00000E');advance(3);sample('fine_mode')
  checks['fine_mode_restored']=not bool(p.navigation.channel12&0o10)
  return dict(passed=all(checks.values()),checks=checks,samples=samples,plant=p.snapshot(),state=c.status(),output_frames=frames,output_sha256=digest.hexdigest(),
              jet_provenance=provenance(),historical_flight_validated=False,complete_csm_modeled=False)
 except Exception as e:
  return dict(passed=False,error=str(e),checks=checks,samples=samples,plant=p.snapshot(),state=c.status(),output_frames=frames)

if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);args=a.parse_args()
 r=run(progress=lambda row:print(json.dumps(row),flush=True));args.output.write_text(json.dumps(r,indent=2)+'\n')
 print(json.dumps(dict(passed=r['passed'],checks=r.get('checks'),error=r.get('error'))));raise SystemExit(0 if r['passed'] else 1)
