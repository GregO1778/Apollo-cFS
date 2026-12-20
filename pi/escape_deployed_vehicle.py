"""D4280 whole-vehicle deployed response with explicit unmeasured 3D closure."""
import copy,math
from reference_frames import rotate
from rigid_body import cross

def lookup(rows,angle):
 a=angle%360
 for l,r in zip(rows,rows[1:]):
  if l[0]<=a<=r[0]:
   f=(a-l[0])/(r[0]-l[0]);return [x+f*(y-x) for x,y in zip(l[1:],r[1:])]
 raise ValueError('Angular coverage required')

class DeployedVehicle:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)-{'continuous_rate_extension','low_mach_rows','rolled_static','coupled_lateral','dynamic_pivot'}!={'diameter_m','area_m2','reference_arm_body_m','rows','rate_rows','incidence_fraction','provenance'}:raise ValueError('Complete deployed model required')
  for k in ('diameter_m','area_m2'):
   if type(c[k]) not in (int,float) or not math.isfinite(c[k]) or c[k]<=0:raise ValueError('Positive reference required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Source/estimate provenance required')
  if type(c['incidence_fraction']) not in (int,float) or not math.isfinite(c['incidence_fraction']) or not 0<=c['incidence_fraction']<=1:raise ValueError('Explicit derivative split required')
  arm=c['reference_arm_body_m']
  if not isinstance(arm,list) or len(arm)!=3 or any(type(x) not in (int,float) or not math.isfinite(x) for x in arm) or math.hypot(*arm)>20:raise ValueError('Bounded reference arm required')
  for name,width in (('rows',4),('rate_rows',2)):
   rows=c[name]
   if not isinstance(rows,list) or len(rows)<3 or any(not isinstance(x,list) or len(x)!=width or any(type(v) not in (int,float) or not math.isfinite(v) for v in x) for x in rows):raise ValueError('Finite rows required')
   if rows[0][0]!=0 or rows[-1][0]!=360 or rows[0][1:]!=rows[-1][1:] or any(a[0]>=b[0] for a,b in zip(rows,rows[1:])):raise ValueError('Complete periodic ordered table required')
  if type(c.get('continuous_rate_extension',False)) is not bool:raise ValueError('Boolean rate model required')
  if 'low_mach_rows' in c:
   low=dict(c)
   low['rows']=low.pop('low_mach_rows')
   DeployedVehicle(low)
  if type(c.get('coupled_lateral',False)) is not bool:raise ValueError('Boolean lateral coupling required')
  if 'rolled_static' in c:
   tables=c['rolled_static']
   if set(tables)!={'30','60'}:raise ValueError('Both roll traces required')
   for rows in tables.values():
    if not rows or rows[0][0]!=0 or rows[-1][0]!=175 or any(len(row)!=7 or not all(map(math.isfinite,row)) for row in rows) or any(x[0]>=y[0] for x,y in zip(rows,rows[1:])):
     raise ValueError('Invalid rolled coefficient coverage')
  if type(c.get('dynamic_pivot',False)) is not bool:raise ValueError('Boolean dynamic pivot required')
  self.config=copy.deepcopy(c);self.previous=None;self.last=None
 def static(self,a,mach):
  rows=self.config['rows']
  ref=lookup(rows,a)
  if 'low_mach_rows' not in self.config:return ref
  if type(mach) not in (float,int) or not math.isfinite(mach) or mach<0:
   raise ValueError('Physical air Mach required')
  fraction=max(0.,min(1.,(mach-.25)/.25))
  low=lookup(self.config['low_mach_rows'],a)
  return [x*(1-fraction)+fraction*y for x,y in zip(low,ref)]
 def coefficients(self,v,mach=None):
  force,moment,a=self.axial_extension(v,mach)
  tables=self.config.get('rolled_static')
  if not tables or not 0<a<180:return force,moment,a
  # Assumed model roll -phi corresponds to positive body Y flow.
  # Apply the Mach .5 residual at constant incidence. Mirror across
  # the pitch plane (moments are axial vectors). Keep the existing
  # closure at 0 and 90 degrees and beyond the lateral meridian.
  phi=math.degrees(math.atan2(abs(v[1]),v[2]))
  if not 0<phi<90:return force,moment,a
  out=force+moment
  for k in (30,60):
   weight=max(0.,1-abs(phi-k)/30)*min(1.,a/10,(180-a)/5)
   if not weight:continue
   angle=min(175.,a)
   alpha=math.radians(angle)
   roll=math.radians(k)
   baseline=self.axial_extension([math.cos(alpha),math.sin(alpha)*math.sin(roll),math.sin(alpha)*math.cos(roll)],.5)
   measured=lookup(tables[str(k)],angle)
   for j,(obs,ref) in enumerate(zip(measured,baseline[0]+baseline[1])):
    parity=-1 if v[1]<0 and j in (1,3,5) else 1
    out[j]+=parity*weight*(obs-ref)
  return out[:3],out[3:],a
 def axial_extension(self,v,mach=None):
  trans=math.hypot(v[1],v[2]);a=math.degrees(math.atan2(trans,v[0]));uy=v[1]/trans if trans else 0.;uz=v[2]/trans if trans else 0.
  p=self.static(a,mach);n=self.static(-a,mach)
  even=[(x+y)/2 for x,y in zip(p,n)];odd=[(x-y)/2 for x,y in zip(p,n)]
  # Exact phi=0 +/-alpha data; declared rotational continuation for unmeasured phi.
  cn,ca,cm=even;on,oa,om=odd
  return [-ca-oa*uz,-on*uy,-on*uz-cn],[0.,om*uz+cm,-om*uy],a
 def rate_coefficients(self,v,alpha,pitch_angle):
  table=self.config['rate_rows']
  if not self.config.get('continuous_rate_extension',False):
   return lookup(table,pitch_angle)[0],lookup(table,alpha)[0]
  # Project the odd signed derivative onto the pitch plane at total
  # incidence. This retains both measured pitch branches and avoids
  # atan2(0,0) switching discontinuously during a lateral broadside.
  # The symmetric component is the estimated yaw derivative.
  transverse=math.hypot(v[1],v[2])
  weight=v[2]/transverse if transverse else 0.
  plus=lookup(table,alpha)[0]
  minus=lookup(table,-alpha)[0]
  even=(plus+minus)*.5
  return even+weight*(plus-minus)*.5,even
 def wrench(self,body,atmosphere,shift,surfaces):
  c=self.config;q=body.rigid.attitude;inv=[q[0],-q[1],-q[2],-q[3]];rho,flow=atmosphere.air_state(body.position,body.velocity);v=rotate(inv,flow);speed=math.hypot(*v);wind_rate=[0.,0.,0.]
  if self.previous is not None and speed>=1:
   time,old=self.previous;elapsed=body.seconds-time;oldspeed=math.hypot(*old)
   if oldspeed>=1 and 0<elapsed<=.02000001:
    a=[x/oldspeed for x in old];b=[x/speed for x in flow];axis=cross(a,b);length=math.hypot(*axis)
    if length>1e-15:
     angle=math.atan2(length,max(-1.,min(1.,sum(x*y for x,y in zip(a,b)))));wind_rate=rotate(inv,[x*angle/(length*elapsed) for x in axis])
  self.previous=(body.seconds,flow[:])
  if c.get('dynamic_pivot'):
   # D-4280 dynamic reference X/D=-.104 from the apex. Transfer the
   # measured response by evaluating flow at the rotating tunnel pivot.
   # Assumes negligible unmeasured dynamic force at that reference.
   v=pivot_flow(v,body.rigid.rate,c['reference_arm_body_m'],shift,c['diameter_m'])
   speed=math.hypot(*v)
  mach=None
  if 'low_mach_rows' in c:
   pressure=atmosphere.pressure(body.position)
   if not math.isfinite(pressure) or pressure<=0 or rho<=0:raise ValueError('Positive local air state required')
   mach=speed*math.sqrt(rho/(1.4*pressure))
  fc,mc,alpha=self.coefficients(v,mach);load=.5*rho*speed**2*c['area_m2'];force=[load*x for x in fc];arm=[x-y for x,y in zip(c['reference_arm_body_m'],shift)];torque=[x+load*c['diameter_m']*y for x,y in zip(cross(arm,force),mc)]
  pitch_angle=math.degrees(math.atan2(v[2],v[0]))%360;derivative,yaw=self.rate_coefficients(v,alpha,pitch_angle)
  rate_scale=.25*rho*speed*c['area_m2']*c['diameter_m']**2
  damping=[0.,rate_scale*derivative*(body.rigid.rate[1]-c['incidence_fraction']*wind_rate[1]),rate_scale*yaw*(body.rigid.rate[2]-c['incidence_fraction']*wind_rate[2])]
  if c.get('coupled_lateral'):
   # Replace the inferred yaw derivative, retaining the measured pitch term.
   # Both forces act along Y and therefore exert no pitch moment.
   panel_origin=shift
   if c.get('dynamic_pivot'):
    panel_origin=c['reference_arm_body_m'][:]
    panel_origin[0]-=.104*c['diameter_m']
   lateral,turn=lateral_increment(v,rho,body.rigid.rate,shift,surfaces,panel_origin)
   force[1]+=lateral
   damping[0],damping[2]=turn
   surfaces=()
  # Only incremental spin torque from old local-panel model. No static loads
  # and no extra pitch/yaw derivative on top of measured whole-body response.
  spin=damping[0]
  for s in surfaces:
   normal=s['normal_body'];arm_s=s['lever_body_m'];rot=cross([body.rigid.rate[0],0.,0.],arm_s);base=sum(x*y for x,y in zip(v,normal));local=[x+y for x,y in zip(v,rot)];speed_n=sum(x*y for x,y in zip(local,normal));linear=s.get('normal_force_model')=='linear_normal_flow'
   scalar=-.5*rho*s['drag_area_m2']*((math.hypot(*local) if linear else abs(speed_n))*speed_n-(speed if linear else abs(base))*base)
   spin+=cross(arm_s,[scalar*x for x in normal])[0]
  damping[0]=spin;torque=[x+y for x,y in zip(torque,damping)]
  self.last=dict(seconds=body.seconds,alpha_deg=alpha,pitch_angle_deg=pitch_angle,force_body_n=force,torque_body_nm=torque,rate_torque_body_nm=damping,rate_coefficient=derivative,source_mach=.5,estimated_mach_and_3d_extension=True,flight_calibrated=False)
  if mach is not None:self.last.update(mach=mach,static_source_mach=[.25,.5])
  return force,torque


def figure5_configuration(base):
 """Replace only the static table, preserving signed damping and all gates."""
 import json
 from pathlib import Path
 source=json.loads((Path(__file__).parent/'references/d4280-figure5-v2.json').read_bytes())
 curves=source['curves']
 if source['mach']!=.5 or source['roll_deg']!=0 or curves['Cm']['px_per_unit']!=133:
  raise ValueError('Unexpected aerodynamic reference')
 columns=[]
 for key in ('CN','CA','Cm'):
  curve=curves[key]
  values={}
  for angle,pixel,value in curve['readings']:
   if angle%360 in values or abs((curve['zero_y']-pixel)/curve['px_per_unit']-value)>5.01e-7:
    raise ValueError('Inconsistent chart reading')
   values[angle%360]=value
  columns.append(values)
 if any(col.keys()!=columns[0].keys() for col in columns) or len(columns[0])!=34:
  raise ValueError('Missing Figure 5 ordinates')
 c=copy.deepcopy(base)
 c['rows']=[[a]+[col[a%360] for col in columns] for a in sorted(columns[0])+[360]]
 c['provenance']=source['scope']+' NASA TN D4280 Figure 5(a-c) Mach 0.5 roll zero. Pitch moment about CM apex, 133 pixels/unit. No flight fit. Retained rate and off-plane assumptions. '+base['provenance']
 DeployedVehicle(c)
 return c


def low_mach_configuration(base):
 """Interpolate the measured front arc. Keep the .50 data outside the bridge."""
 import json
 from pathlib import Path
 source=json.loads((Path(__file__).parent/'references/d4280-mach025.json').read_bytes())
 c=figure5_configuration(base)
 columns=[source['curves'][key] for key in ('CN','CA','Cm')]
 angles=source['angles']
 if angles[0]!=-10 or angles[-1]!=175 or any(len(v)!=len(angles) for _,_,v in columns):
  raise ValueError('Incomplete low Mach data')
 rows=[[angle%360]+[(zero-pixels[i])/scale for zero,scale,pixels in columns] for i,angle in enumerate(angles)]
 rows.extend(row[:] for row in c['rows'] if 190<=row[0]<=320)
 rows.sort()
 rows.append([360]+rows[0][1:])
 c['low_mach_rows']=rows
 c['provenance']+=' Figure 5 Mach 0.25 front arc, ideal gas gamma 1.4. Linear blend in Mach clamped to [.25,.5]. Estimated 175 to 190 degree bridge into measured Mach .5 aft data. Rate derivatives remain Mach .5.'
 DeployedVehicle(c)
 return c


def rolled_configuration(base):
 # Figure 6 force signs are assigned using the same CN/CA convention
 # as Figure 5. Sideslip mapping and interpolation are engineering assumptions.
 from d4280_rolled_static import load
 c=copy.deepcopy(base)
 c['rolled_static']={}
 for k in (30,60):
  columns={v['coefficient']:{r['alpha_deg']:r['coefficient'] for r in v['rows'] if r['alpha_deg']>=0}
           for v in load()['curves'] if v['canard_roll_deg']==-k and v['mach']==.5}
  c['rolled_static'][str(k)]=[[a,-columns['CA'][a],columns['CY'][a],-columns['CN'][a],
                              columns['Cl'][a],columns['Cm'][a],columns['Cn'][a]] for a in sorted(columns['CA'])]
 c['provenance']+=' Figure 6 Mach 0.5 static residual. Estimated reflected axes, linear roll interpolation, constant Mach residual and polar tapers. No dynamic roll data.'
 DeployedVehicle(c)
 return c


def pivot_flow(v,rate,apex,center,diameter):
 arm=[x-y for x,y in zip(apex,center)]
 arm[0]-=.104*diameter
 return [x+y for x,y in zip(v,cross(rate,arm))]


def lateral_increment(v,rho,rate,shift,surfaces,origin=None):
 # Linear local-flow law frozen at free-stream speed, dissipative
 # in angular velocity. Static side force remains in the tunnel model.
 if not surfaces:raise ValueError('Lateral response needs panel geometry')
 load=roll=yaw=0.
 speed=math.hypot(*v)
 for panel in surfaces:
  if list(panel['normal_body']) not in ([0,1,0],[0,-1,0]) or panel.get('normal_force_model')!='linear_normal_flow':
   raise ValueError('Lateral linear panels required')
  x=panel['lever_body_m'][0]-shift[0]
  z=panel['lever_body_m'][2]-shift[2]
  dx,dz=x,z
  if origin is not None:
   dx=panel['lever_body_m'][0]-origin[0]
   dz=panel['lever_body_m'][2]-origin[2]
  delta=-.5*rho*panel['drag_area_m2']*speed*(rate[2]*dx-rate[0]*dz)
  load+=delta
  roll-=z*delta
  yaw+=x*delta
 return load,(roll,yaw)
