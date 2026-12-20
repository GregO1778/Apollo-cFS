"""Original P51/P27/P34/P40 orbital transfer with finite SPS and live IMU.

Synthetic circular Earth orbit, source SPS parameters, estimated mechanics.
No host erasable writes, scripted actuators, or reference trajectory forcing.
This qualifies this powered maneuver, not historical flight or docking/entry.
"""
import argparse,hashlib,json,math
from pathlib import Path
from original_runtime import Computer
from kepler_reference import propagate as reference_orbit
from cm_rendezvous_navigation import predict as predict_navigation
from cm_residual_crew import translation_word,pulse_seconds
from csm_rcs_vehicle import CsmRcsVehicle
from csm_mass_properties import vehicle as configuration
from run_csm_rcs_cfs_acceptance import feedback
from cm_star_alignment import procedure
from lm_star_alignment import assess as assess_alignment
from agc_p27 import apply_physical_state,apply_block
from cm_synthetic_ephemeris import load as load_ephemeris,gravity as orbit_gravity
from agc_rendezvous_target import read as read_target,assess as assess_target
from agc_state_units import decode_arithmetic,encode
from csm_sps_configuration import configuration as sps_configuration,provenance
from csm_sps_loads import load
from saturn_navigation_acceptance import model_source_identity

def run(computer=None,progress=None,terminal_braking=False,target_lead_rad=.005,braking_mode="rcs",continuation=None):
 if type(target_lead_rad) not in (int,float) or not math.isfinite(target_lead_rad) or not 0<target_lead_rad<=.005:raise ValueError("Target lead must be within the declared (0,0.005] rad fixture envelope")
 c=computer or Computer('Artemis072');c.command(dict(command='wire_enable'))
 config=configuration()
 config.update(position_m=[6678166.,0.,0.],velocity_m_s=[0.,math.sqrt(3.986032e14/6678166.),0.],mu_m3_s2=3.986032e14,radius_m=6378166.)
 config['gravity']=orbit_gravity();reference_mu=config['mu_m3_s2']*(1+1.5*config['gravity']['j2']*(config['radius_m']/6678166.)**2);config['velocity_m_s']=[0.,math.sqrt(reference_mu/6678166.),0.]
 p=CsmRcsVehicle(config);raw_advance=c.advance;trace=[];checks={};transitions=[];power_start=None;power_stop=None;peak_rate=0.;pulse_start=None;pulse_stop=None
 trim=[];frames=0;digest=hashlib.sha256();before=model_source_identity();loads=None;targeting=None;intercept=None;midcourse=None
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
  for key in text:c.command(dict(command='key',key={'V':'VERB','N':'NOUN','E':'ENTER','R':'RSET','P':'PRO','K':'KEY REL'}.get(key,key)))
  advance(.2)
 def sample(name):
  s=c.status();row=dict(name=name,seconds=p.seconds,dsky=s['dsky'],reference_valid=s['pgns_initialization']['reference_matrix_valid'],
   sps_burned=p.sps.burned,rcs_burned=p.rcs.burned,rate=p.body.rate[:],channel12=p.navigation.channel12,tvc_pulses=p.sps.tvc.pulses[:])
  trace.append(row)
  if progress:progress(row)
 def register(s):
  if len(s)!=6 or s[0] not in '+-' or not s[1:].isdigit():raise ValueError('Expected signed DSKY decimal register')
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
  ephemeris=load_ephemeris(c);pole=apply_block(c,0o1711,[0,0,0,0,0o37777,0o37777])
  checks['initialized_ephemeris_and_pole']=ephemeris['passed'] and pole['passed']
  c.lib.cpu_input(0o31,0o37777)
  for seq in ('V48E','V24E11102E11111E','P','V24E+27924E+00000E','P','P','V46E'):keys(seq)
  now=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
  initial_position=p.position[:];initial_velocity=p.velocity[:];target_epoch=p.seconds
  lead=target_lead_rad
  def rotate_target(v):return [v[0]*math.cos(lead)-v[1]*math.sin(lead),v[0]*math.sin(lead)+v[1]*math.cos(lead),v[2]]
  target_position=rotate_target(initial_position);target_velocity=rotate_target(initial_velocity)
  state_load=apply_physical_state(c,'CSM',initial_position,initial_velocity,now,'earth');checks['original_state_load']=state_load['passed'];sample('state_loaded')
  target_load=apply_physical_state(c,'LM',target_position,target_velocity,now,'earth')
  checks['original_target_load']=target_load['passed'];sample('target_loaded')
  def wait_display(program,verb,noun,timeout=90):
   for _ in range(round(timeout/.2)):
    d=c.status()['dsky']
    if (d['program'],d['verb'],d['noun'])==(program,verb,noun):
     advance(1.)
     d=c.status()['dsky']
     if (d['program'],d['verb'],d['noun'])==(program,verb,noun):
      sample('ready_'+program+'_'+verb+'_'+noun);return
    advance(.2)
   raise ValueError('Timed out waiting for '+str((program,verb,noun))+': '+str(c.status()['dsky']))
  def prepare_targeting():
   keys('V37E34E');wait_display('34','50','25');keys('E');keys('V56E');keys('K');wait_display('34','06','37')
   keys('V25E+00000E+00020E+00000E');keys('K');sample('time_loaded');keys('P');wait_display('34','06','55')
   keys('V25E+00000E+00000E+03000E');keys('K');keys('P');wait_display('34','16','45')
   keys('P');wait_display('34','06','55')
   keys('P');wait_display('34','06','58')
   keys('P');wait_display('34','06','81')
   keys('P');wait_display('34','16','45')
   keys('P');advance(5);sample('P34_complete')
   solution=read_target(c);verification=assess_target(solution,config['mu_m3_s2']);checks['independent_targeting_consistency']=verification['passed']
   targeting=dict(solution=solution,verification=verification)
   if not verification['passed']:raise ValueError('Original target failed independent conic consistency check')
   def read_time(address):
    return decode_arithmetic([c.lib.cpu_memory(address//0o400,address%0o400+i) for i in range(2)],2**28/100)
   targeting=dict(initial_lead_rad=lead,solution=solution,verification=verification,tig_agc_s=read_time(0o3412),intercept_agc_s=read_time(0o3655),
                  target_epoch_physical_s=target_epoch,target_epoch_agc_s=now,
                  initial_target_position_m=target_position,initial_target_velocity_m_s=target_velocity)
   targeting['intercept_physical_s']=target_epoch+targeting['intercept_agc_s']-now
   checks['future_intercept']=targeting['intercept_physical_s']>p.seconds and targeting['intercept_agc_s']>targeting['tig_agc_s']
   if not checks['future_intercept']:raise ValueError('Original P34 did not retain a future interception')
   return targeting
  targeting=prepare_targeting()
  keys('V37E40E');advance(10);sample('P40')
  for _ in range(4):keys('P');advance(5);sample('P40_proceed')
  accepted=False;ignition_authorized=False;navigation_refreshed=False;refresh=None
  for i in range(160):
   advance(.2 if 1190<=p.seconds<1205 and not ignition_authorized else 10);s=c.status()['dsky']
   if i%6==0 or s['verb']=='99' or p.sps.command:sample('flight')
   if s['verb']=='50' and s['noun']=='18' and not accepted:
    keys('E');accepted=True;sample('attitude_accepted')
    if not navigation_refreshed:
     keys('V37E00E');advance(2.)
     refresh_time=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
     departure_physical=target_epoch+1200.-now
     predicted=predict_navigation(p.position,p.velocity,departure_physical-p.seconds,config['mu_m3_s2'],config['radius_m'],config['gravity']['j2'])
     partner=reference_orbit(target_position,target_velocity,departure_physical-target_epoch,reference_mu)
     refresh=dict(epoch_physical_s=p.seconds,epoch_agc_s=refresh_time,
                  load_epoch_agc_s=1200.,predicted_csm=predicted,
                  basis='Synthetic ground J2 coast prediction to ignition epoch; original P27 transport, no physical state reset')
     refresh['csm']=apply_physical_state(c,'CSM',predicted['position_m'],predicted['velocity_m_s'],1200.,'earth')
     refresh['target']=apply_physical_state(c,'LM',partner['position_m'],partner['velocity_m_s'],1200.,'earth')
     checks['preburn_navigation_refresh']=refresh['csm']['passed'] and refresh['target']['passed']
     targeting=prepare_targeting();navigation_refreshed=True
     keys('V37E40E');advance(10);sample('P40_refreshed')
     for _ in range(4):keys('P');advance(5)
     accepted=False;continue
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
   sps_delivered_velocity=abs(delivered)>1.0,
   mass_conserved=abs(p.sps.mass+p.sps.burned-1800.)<1e-6,
   healthy=not p.fault and not final.get('failure'),
   model_sources_unchanged=all(model_source_identity().get(k)==v for k,v in before.items()))
  if not checks['original_P40_cutoff']:raise ValueError('No original P40 cutoff; coast acceptance inhibited')
  burn_final=final
  keys('P');wait_display('40','16','85')
  def trim_residual(program,max_pulse=1.,deadband=.25):
   rows=[];stable=0;remaining=None
   try:
    for _ in range(60 if max_pulse>1 else 30):
     previous=None
     for _display in range(20):
      d=c.status()['dsky']
      if (d['program'],d['verb'],d['noun'])!=(program,'16','85'):
       raise ValueError('Original N85 lost during crew residual trim')
      try:reading=[register(x) for x in d['registers']]
      except ValueError:reading=None
      if reading is not None and reading==previous:break
      previous=reading;advance(.2)
     else:raise ValueError('No coherent signed N85 display within four seconds')
     remaining=reading;word=translation_word(remaining,deadband)
     pulse=pulse_seconds(remaining,deadband,max_pulse)
     rows.append(dict(seconds=p.seconds,residual_m_s=remaining,channel31=word,pulse_s=pulse))
     if pulse:c.lib.cpu_input(0o31,word);advance(pulse)
     c.lib.cpu_input(0o31,0o37777);advance(2.5)
     stable=stable+1 if word==0o37777 else 0
     if stable>=3:break
     if p.seconds>=targeting['intercept_physical_s']-10:break
   finally:c.lib.cpu_input(0o31,0o37777)
   sample('residual_trim_'+program)
   return dict(passed=stable>=3 and math.hypot(*remaining)<1.,rows=rows,residual_m_s=remaining)
  def finish_program():
   keys('P')
   for _ in range(150):
    if c.status()['dsky']['verb']=='37':break
    advance(.2)
   else:raise ValueError('Original program did not request next program')
   advance(1);keys('00E')
   for _ in range(150):
    if c.status()['dsky']['program']=='00':
     advance(1);sample('P00_handoff');return
    advance(.2)
   raise ValueError('Original program did not enter P00: '+str(c.status()['dsky']))
  trim_result=trim_residual('40');trim=trim_result['rows']
  checks['target_delta_velocity']=trim_result['passed']
  finish_program()
  mid_epoch=p.seconds;mid_clock=decode_arithmetic([c.lib.cpu_memory(0,x) for x in (0o24,0o25)],2**28/100)
  mid_target=reference_orbit(target_position,target_velocity,mid_epoch-target_epoch,reference_mu)
  midcourse=dict(epoch_physical_s=mid_epoch,epoch_agc_s=mid_clock)
  midcourse['csm_update']=apply_physical_state(c,'CSM',p.position[:],p.velocity[:],mid_clock,'earth')
  midcourse['target_update']=apply_physical_state(c,'LM',mid_target['position_m'],mid_target['velocity_m_s'],mid_clock,'earth')
  midcourse['lead_load']=apply_block(c,0o2021,encode(60.,2**28/100))
  checks['midcourse_navigation_update']=all(midcourse[k]['passed'] for k in ('csm_update','target_update','lead_load'))
  midcourse['before_target']=read_target(c)
  keys('V37E35E');wait_display('35','50','25');keys('E');advance(1.)
  keys('V56E');advance(1.);keys('K');wait_display('35','16','45');keys('P')
  for _pass in range(3):
   wait_display('35','06','81');keys('P');wait_display('35','16','45');keys('P')
   for _wait in range(450):
    d=c.status()['dsky']
    if d['verb']=='37' or (d['verb'],d['noun'])==('06','81'):break
    advance(.2)
   else:raise ValueError('P35 did not finish or request its final targeting pass')
   if d['verb']=='37':break
  else:raise ValueError('P35 exceeded bounded calculation passes')
  midcourse['solution']=read_target(c);midcourse['verification']=assess_target(midcourse['solution'],config['mu_m3_s2'])
  checks['original_P35_target']=midcourse['verification']['passed']
  if not checks['original_P35_target']:raise ValueError('P35 target failed independent conic consistency')
  sample('P35_complete')
  advance(1);keys('41E');advance(10);keys('P');wait_display('41','50','18')
  keys('E');wait_display('41','16','85',120)
  mid_tig=target_epoch+midcourse['solution']['tig_agc_s']-now
  while p.seconds<mid_tig:advance(.2)
  midcourse['execution']=trim_residual('41',10.,.5)
  checks['original_P41_correction']=midcourse['execution']['passed'] and not p.sps.command
  # Keep the original computer and physical IMU running throughout the coast.
  end=targeting['intercept_physical_s']
  if not p.seconds < end < 3600:raise ValueError('Intercept outside bounded engineering fixture')
  finish_program()
  while p.seconds+.02001<end:
   advance(min(10.,math.floor((end-p.seconds)/.02)*.02))
   if len(trace)<200:sample('coast')
  target=reference_orbit(target_position,target_velocity,p.seconds-target_epoch,reference_mu)
  unforced=reference_orbit(initial_position,initial_velocity,p.seconds-target_epoch,reference_mu)
  miss=math.dist(p.position,target['position_m']);baseline=math.dist(unforced['position_m'],target['position_m'])
  intercept=dict(seconds=p.seconds,target=target,vehicle_position_m=p.position[:],vehicle_velocity_m_s=p.velocity[:],
                 miss_distance_m=miss,relative_speed_m_s=math.dist(p.velocity,target['velocity_m_s']),
                 no_maneuver_miss_distance_m=baseline,reference='Independent analytic equatorial circular J2 orbit; effective mu valid only on this circular reference')
  # Predeclared engineering capture-neighborhood gate, not a docking or historical tolerance.
  checks.update(coast_engine_off=not p.sps.command,intercept_neighborhood=miss<1000.,
                intercept_improves_unforced=miss<baseline*.1,healthy_coast=not p.fault)
  checks['model_sources_unchanged']=all(model_source_identity().get(k)==v for k,v in before.items())
  first_burn_measurements=dict(residual_m_s=residual,delivered_m_s=delivered,peak_powered_rate_rad_s=peak_rate,powered_tvc_pulses=[b-a for a,b in zip(pulse_start,pulse_stop)] if pulse_start and pulse_stop else None)
  braking=None
  if terminal_braking:
   if not all(checks.values()):raise ValueError('Braking inhibited because preceding transfer checks failed')
   from cm_terminal_braking import execute
   from cm_braking_attitude import prepare
   target_at=lambda seconds:reference_orbit(target_position,target_velocity,seconds-target_epoch,reference_mu)
   if braking_mode=='sps':
    from cm_sps_braking import execute as sps_brake
    braking=sps_brake(c,p,advance,keys,wait_display,finish_program,target_at,progress)
   elif braking_mode=='rcs':
    braking=execute(c,p,advance,target_at,progress,prepare=lambda:prepare(c,p,advance,keys,target_at,progress))
   else:raise ValueError('Unknown braking mode')
   checks['continuous_crew_braking']=braking['passed']
  continuation_result=None
  if continuation is not None:
   if not braking or not braking['passed']:raise ValueError('Approach inhibited until continuous braking passes')
   continuation_result=continuation(c,p,advance,keys,wait_display,finish_program,target_at,raw_advance,progress)
   checks['continuous_approach_docking']=continuation_result['passed']
  checks['model_sources_unchanged']=all(model_source_identity().get(k)==v for k,v in before.items())
  final=c.status()
  return dict(continuation=continuation_result,terminal_braking=braking,passed=all(checks.values()),checks=checks,samples=trace,targeting=targeting,intercept=intercept,navigation_refresh=refresh,residual_trim=trim,midcourse=midcourse,burn_state=burn_final,plant=p.snapshot(),state=final,transitions=transitions,
   output_frames=frames,output_sha256=digest.hexdigest(),loads=loads,source_sha256=before,sps_provenance=provenance(),
   measurements=first_burn_measurements,
   historical_flight_validated=False,complete_csm_modeled=False)
 except Exception as error:
  if midcourse is not None:midcourse['diagnostic_target']=read_target(c)
  return dict(passed=False,error=str(error),checks=checks,samples=trace,plant=p.snapshot(),state=c.status(),transitions=transitions,loads=loads,source_sha256=before,targeting=targeting,intercept=intercept,residual_trim=trim,midcourse=midcourse)
 finally:c.advance=raw_advance

if __name__=='__main__':
 a=argparse.ArgumentParser();a.add_argument('--output',type=Path,required=True);a.add_argument('--terminal-braking',action='store_true');a.add_argument('--target-lead-rad',type=float,default=.005);a.add_argument('--braking-mode',choices=('rcs','sps'),default='rcs');args=a.parse_args()
 r=run(progress=lambda row:print(json.dumps(row),flush=True),terminal_braking=args.terminal_braking,target_lead_rad=args.target_lead_rad,braking_mode=args.braking_mode);args.output.write_text(json.dumps(r,indent=2)+'\n')
 print(json.dumps(dict(passed=r['passed'],checks=r.get('checks'),error=r.get('error'))));raise SystemExit(not r['passed'])
