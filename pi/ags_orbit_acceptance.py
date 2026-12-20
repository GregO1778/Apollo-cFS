"""Independent physical-state checks for original FP8 orbital abort cutoff.

Targets are read from unmodified FP8, not used to drive the vehicle. Limits
are documented software-bench estimates: 500 m predicted burnout radius,
2 m/s orbital-energy equivalent speed and 2 m/s radial speed. They are not
historical-flight uncertainty bounds. Reject starvation or power-loss stops.
"""
import math
TARGET_ADDRESSES=dict(AL=0o177,RF=0o347,RFDOT=0o423,S10=0o410)
LIMITS=dict(radius_m=500.,energy_speed_m_s=2.,radial_m_s=2.)
def on(row):
 word=row['ags_ports'][16];return not word&0o2000 and bool(word&0o1000)
def assess(trace,mu=4.9028e12):
 checks={};details={}
 try:
  stops=[b for a,b in zip(trace,trace[1:]) if on(a) and not on(b)]
  checks['one_original_engine_off']=len(stops)==1
  if len(stops)!=1:raise ValueError('Exactly one original positive-ON to OFF transition required')
  x=stops[0];v=x['vehicle'];w=x['target_words']
  def signed(value):
   if type(value) is not int or not 0<=value<=0o777777:raise ValueError('Raw 18-bit target required')
   return value if value<0o400000 else value-0o1000000
  a=signed(w['AL'])*64*.3048;rf=signed(w['RF'])*64*.3048;rd=signed(w['RFDOT'])*.3048/16
  r=math.hypot(*v['position_m']);speed=math.hypot(*v['velocity_m_s']);radial=sum(p*q for p,q in zip(v['position_m'],v['velocity_m_s']))/r
  target_speed=math.sqrt(mu*(2/r-1/a));errors=dict(radius_m=r-rf,energy_speed_m_s=speed-target_speed,radial_m_s=radial-rd)
  checks.update(orbit_insertion_mode=w['S10']==0,finite_targets=all(math.isfinite(z) and z>0 for z in (a,rf,target_speed)),aps_reserve=v['fuel_kg']>100.,rcs_reserve=v['rcs']['fuel_kg']>10.,pressure_available=v['flight_services']['aps_pressurized'] is True,power_available=v['flight_services']['guidance_power_available'] is True,physical_cutoff=v['ascent_engine']['average_thrust_n']==0,post_cutoff_coast=trace[-1]['seconds']-x['seconds']>=14.8)
  checks.update({k:abs(e)<=LIMITS[k] for k,e in errors.items()})
  details=dict(seconds=x['seconds'],target_semimajor_m=a,target_radius_m=rf,target_radial_m_s=rd,physical_radius_m=r,physical_speed_m_s=speed,target_energy_speed_m_s=target_speed,physical_radial_m_s=radial,errors=errors,aps_reserve_kg=v['fuel_kg'],rcs_reserve_kg=v['rcs']['fuel_kg'])
 except (KeyError,ValueError,TypeError,IndexError,ZeroDivisionError) as e:checks['complete_evidence']=False;details['error']=str(e)
 return dict(passed=bool(checks) and all(checks.values()),checks=checks,cutoff=details,tolerances=LIMITS.copy(),scope='Synthetic initialized FP8 orbital abort with failed PGNS sensors; source targets and independent physical orbital-energy comparison',historical_trajectory_validated=False)
