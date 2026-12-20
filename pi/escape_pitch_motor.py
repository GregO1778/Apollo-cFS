"""Optional finite escape pitch motor; source totals, estimated installation.

NASA TN D-7083, pp. 2-3: nominal impulse 1750 lbf s, grain about 8.9 lb.
The pulse shape, lever arm, direction and electrical arming are explicit inputs;
these are not recovered Apollo 17 calibration or complete escape qualification.
"""
import copy,math
from rigid_body import cross

class EscapePitchMotor:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)-{'rise_to_80_s'}!={'armed','failed','fuel_kg','impulse_n_s','duration_s','direction_body','lever_body_m','provenance'}:raise ValueError('Complete pitch motor configuration required')
  if any(type(c[k]) is not bool for k in ('armed','failed')):raise ValueError('Explicit pitch arming and failure contacts required')
  for k in ('fuel_kg','impulse_n_s','duration_s'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive finite pitch motor inputs required')
  for k in ('direction_body','lever_body_m'):
   if not isinstance(c[k],list) or len(c[k])!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in c[k]):raise ValueError('Finite three-component motor geometry required')
  if abs(math.hypot(*c['direction_body'])-1)>1e-12 or math.hypot(*c['lever_body_m'])>20:raise ValueError('Unit direction and bounded installation required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Motor installation provenance required')
  if 'rise_to_80_s' in c:
   t=c['rise_to_80_s']
   if type(t) not in (int,float) or not .060<=t<=.120 or 2*t/.8>c['duration_s']:
    raise ValueError('Pitch rise outside the D-7083 interval or pulse duration')
  self.config=copy.deepcopy(c);self.elapsed=0.;self.burned=0.;self.impulse=0.
 def cumulative(self,t):
  # D-7083 Table I constrains the 80% rise point only. A symmetric
  # trapezoid and uniform effective exhaust velocity are estimates.
  duration=self.config['duration_s']
  ramp=self.config['rise_to_80_s']/.8
  area=duration-ramp
  if t<ramp:return t*t/(2*ramp*area)
  if t>duration-ramp:return 1-(duration-t)**2/(2*ramp*area)
  return (t-ramp/2)/area
 def step(self,dt):
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Bounded pitch motor step required')
  c=self.config;fraction=0.
  if c['armed'] and not c['failed']:
   new=min(c['duration_s'],self.elapsed+dt)
   if 'rise_to_80_s' in c:fraction=self.cumulative(new)-self.cumulative(self.elapsed)
   else:fraction=(new-self.elapsed)/c['duration_s']
   self.elapsed=new
  fuel=c['fuel_kg']*fraction;impulse=c['impulse_n_s']*fraction
  force=[x*impulse/dt for x in c['direction_body']];torque=cross(c['lever_body_m'],force)
  self.burned+=fuel;self.impulse+=impulse
  return fuel,force,torque
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),elapsed_s=self.elapsed,fuel_kg=self.config['fuel_kg']-self.burned,burned_kg=self.burned,impulse_n_s=self.impulse,flight_calibrated=False)

def source_estimate(*,armed,lever_body_m,direction_body):
 return dict(armed=armed,failed=False,fuel_kg=8.9*.45359237,impulse_n_s=1750.*4.4482216152605,duration_s=.5,lever_body_m=lever_body_m,direction_body=direction_body,provenance='NASA TN D-7083 pp. 2-3 nominal impulse and approximate grain mass; estimated uniform 0.5 s pulse and explicitly supplied installation/arming; https://ntrs.nasa.gov/api/citations/19730010175/downloads/19730010175.pdf')
