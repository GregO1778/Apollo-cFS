"""Source-informed whole-LEV coefficients with explicitly estimated extensions."""
import math
from reference_frames import rotate
from rigid_body import cross

def validate(config):
 if not isinstance(config,dict) or set(config)-{'pitch_moment_rows','pitch_moment_provenance'}!={'reference_area_m2','reference_diameter_m','reference_arm_body_m','rows','provenance'}:raise ValueError('Complete whole-vehicle coefficient configuration required')
 if 'pitch_moment_rows' in config or 'pitch_moment_provenance' in config:
  rows=config.get('pitch_moment_rows');provenance=config.get('pitch_moment_provenance')
  if not isinstance(provenance,str) or not provenance.strip() or not isinstance(rows,list) or len(rows)<3:raise ValueError('Periodic pitch table and provenance required')
  if any(not isinstance(row,list) or len(row)!=2 or any(type(x) not in (int,float) or not math.isfinite(x) for x in row) for row in rows):raise ValueError('Finite pitch samples required')
  if rows[0][0]!=0 or rows[-1][0]!=360 or rows[0][1]!=rows[-1][1] or any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('Ordered continuous periodic pitch table required')
 for key in ('reference_area_m2','reference_diameter_m'):
  if type(config[key]) not in (int,float) or not math.isfinite(config[key]) or config[key]<=0:raise ValueError('Positive finite aerodynamic reference required')
 arm=config['reference_arm_body_m']
 if not isinstance(arm,list) or len(arm)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in arm) or math.hypot(*arm)>20:raise ValueError('Bounded finite aerodynamic reference arm required')
 if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Explicit aerodynamic provenance required')
 rows=config['rows']
 if not isinstance(rows,list) or len(rows)<2:raise ValueError('Full angular coefficient table required')
 for row in rows:
  if not isinstance(row,list) or len(row)!=4 or any(type(x) not in (int,float) or not math.isfinite(x) for x in row):raise ValueError('Finite angle/CN/CA/Cm rows required')
  angle,cn,ca,cm=row
  if not 0<=angle<=180 or cn<0 or ca*math.cos(math.radians(angle)) < -1e-12:raise ValueError('Dissipative symmetric body force closure required')
 if rows[0][0]!=0 or rows[-1][0]!=180 or any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('Strictly ordered complete zero-to-180-degree table required')
 if any(row[1]!=0 or row[3]!=0 for row in (rows[0],rows[-1])):raise ValueError('Axial symmetry at both poles required')

def wrench(body,atmosphere,config,shift):
 if 'panels' in config:
  raise ValueError('Panel investigation is separately preserved; use coefficient configuration')
 q=body.rigid.attitude;inverse=[q[0]]+[-x for x in q[1:]];arm=[x-y for x,y in zip(config['reference_arm_body_m'],shift)]
 # Static whole-vehicle coefficients use the vehicle freestream. The
 # coefficient moment reference is not a physical aerodynamic sensor point.
 # Sampling omega cross reference-arm here invents reference-dependent loads;
 # rotational derivatives must be modeled separately from static coefficients.
 rho,relative=atmosphere.air_state(body.position,body.velocity);v=rotate(inverse,relative);speed=math.hypot(*v);trans=math.hypot(v[1],v[2]);alpha=math.degrees(math.atan2(trans,v[0]));cn=ca=cm=0.
 for left,right in zip(config['rows'],config['rows'][1:]):
  if left[0]<=alpha<=right[0]:
   fraction=(alpha-left[0])/(right[0]-left[0]);cn,ca,cm=[x+fraction*(y-x) for x,y in zip(left[1:],right[1:])];break
 load=.5*rho*speed*speed*config['reference_area_m2'];uy=v[1]/trans if trans else 0.;uz=v[2]/trans if trans else 0.;f=[-load*ca,-load*cn*uy,-load*cn*uz];t=cross(arm,f);t=[t[0],t[1]+load*config['reference_diameter_m']*cm*uz,t[2]-load*config['reference_diameter_m']*cm*uy]
 if 'pitch_moment_rows' in config:
  # Signed pitch response is not constrained to zero at reverse axial flow.
  # The yaw moment retains the separate axisymmetric engineering closure.
  pitch_angle=math.degrees(math.atan2(v[2],v[0]))%360
  pitch_cm=0.
  for left,right in zip(config['pitch_moment_rows'],config['pitch_moment_rows'][1:]):
   if left[0]<=pitch_angle<=right[0]:
    fraction=(pitch_angle-left[0])/(right[0]-left[0]);pitch_cm=left[1]+fraction*(right[1]-left[1]);break
  t[1]=cross(arm,f)[1]+load*config['reference_diameter_m']*pitch_cm
 return f,t,dict(seconds=body.seconds,alpha_deg=alpha,dynamic_pressure_pa=.5*rho*speed*speed,force_body_n=f,torque_body_nm=t,coefficients=[cn,ca,cm],estimated_angle_extension=alpha>40.,flight_calibrated=False)
