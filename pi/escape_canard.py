"""Powered escape-canard deployment and estimated flat-plate aerodynamic loads.

NASA TN D-7083 describes canard-induced turnaround; no recovered aerodynamic
coefficients are implied. Installation, drag areas and delay are explicit inputs.
"""
import copy,math
from cm_pyro_power import CmPyroPower
from reference_frames import rotate,vector
from rigid_body import cross

class EscapeCanard:
 def __init__(self,c,*,automatic=True):
  if type(automatic) is not bool:raise ValueError('Explicit canard command policy required')
  self.automatic=automatic;self.trigger_at=None
  if not isinstance(c,dict) or set(c)-{'whole_vehicle_damping','pitch_table'}!={'delay_s','circuits','response','surfaces','provenance'}:raise ValueError('Complete canard configuration required')
  if type(c['delay_s']) not in (int,float) or not math.isfinite(c['delay_s']) or c['delay_s']<0:raise ValueError('Finite nonnegative deployment delay required')
  if not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Canard engineering provenance required')
  if not isinstance(c['surfaces'],list) or not c['surfaces']:raise ValueError('Explicit canard surfaces required')
  for s in c['surfaces']:
   if not isinstance(s,dict) or set(s)-{'normal_force_model'}!={'drag_area_m2','normal_body','lever_body_m'}:raise ValueError('Complete surface installation required')
   if s.get('normal_force_model','crossflow') not in ('crossflow','linear_normal_flow'):raise ValueError('Known explicit normal-force estimate required')
   if type(s['drag_area_m2']) not in (int,float) or not math.isfinite(s['drag_area_m2']) or s['drag_area_m2']<=0:raise ValueError('Positive finite canard drag area required')
   normal=vector(s['normal_body'],3,'Surface normal');lever=vector(s['lever_body_m'],3,'Canard lever')
   if abs(math.hypot(*normal)-1)>1e-12 or math.hypot(*lever)>20:raise ValueError('Unit normal and bounded canard lever required')
  damping=c.get('whole_vehicle_damping')
  if damping is not None:
   if not isinstance(damping,dict) or set(damping)!={'ratio','provenance'} or type(damping['ratio']) not in (int,float) or not math.isfinite(damping['ratio']) or not 0<damping['ratio']<=2 or not isinstance(damping['provenance'],str) or not damping['provenance'].strip():raise ValueError('Explicit bounded damping ratio and provenance required')
  table=c.get('pitch_table',{})
  if 'unsteady_pitch_fraction' in table:
   ratio=table['unsteady_pitch_fraction']
   if type(ratio) not in (int,float) or not math.isfinite(ratio) or not 0<=ratio<=1 or not isinstance(table.get('unsteady_provenance'),str) or not table['unsteady_provenance'].strip():raise ValueError('Bounded explicit unsteady pitch estimate required')
  self.previous_flow=None;self.flow_pitch_rate=0.
  self.damping_last=None
  self.config=copy.deepcopy(c);self.power=CmPyroPower(c['circuits'],c['response']);self.commanded=False;self.attachment='CM_ESCAPE';self.deployed_at=None;self.force=[0.,0.,0.];self.torque=[0.,0.,0.];self.events=[]
 def queue_abort_contact(self,seconds):
  if self.automatic:raise ValueError('External contact requires automatic-abort sequence ownership')
  if type(seconds) not in (int,float) or not math.isfinite(seconds) or seconds<self.power.seconds:raise ValueError('Canard contact cannot precede its physical clock')
  if self.trigger_at is None:
   self.trigger_at=seconds;self.events.append(dict(seconds=seconds,event='automatic_abort_contact'))
 def move_to_tower(self,offset_body_m,seconds):
  if self.attachment!='CM_ESCAPE':raise ValueError('Canard installation already transferred')
  offset=vector(offset_body_m,3,'Tower COM displacement')
  for surface in self.config['surfaces']:surface['lever_body_m']=[x-y for x,y in zip(surface['lever_body_m'],offset)]
  if 'pitch_table' in self.config:self.config['pitch_table']['balance_arm_body_m']=[x-y for x,y in zip(self.config['pitch_table']['balance_arm_body_m'],offset)]
  self.attachment='ESCAPE_TOWER';self.force=[0.,0.,0.];self.torque=[0.,0.,0.];self.events.append(dict(seconds=seconds,event='canards_departed_with_tower',tower_offset_body_m=offset))
 def set_power(self,circuit,powered,seconds):
  trial=copy.deepcopy(self.power);trial.advance(seconds);trial.set_power(circuit,powered,seconds);self.power=trial
 def wrench(self,body,dt,release_seconds,atmosphere):
  if body.name!=self.attachment:raise ValueError('Canard force applied to the wrong physical body')
  if atmosphere is None or body.rigid is None:raise ValueError('Canard needs physical atmosphere and released-body attitude')
  if type(dt) not in (int,float) or not math.isfinite(dt) or not 0<dt<=.020000001:raise ValueError('Bounded canard slice required')
  if type(release_seconds) not in (int,float) or not math.isfinite(release_seconds) or not 0<=release_seconds<=body.seconds+1e-9:raise ValueError('Actual prior escape release required')
  # Shortest-arc freestream angular rate in inertial coordinates. A separate
  # incidence-rate derivative may respond to moving flow without changing the
  # fixed-wind sum of damping derivatives. Values are explicitly estimated.
  if self.config.get('pitch_table',{}).get('unsteady_pitch_fraction',0):
   _,flow=atmosphere.air_state(body.position,body.velocity);speed=math.hypot(*flow);self.flow_pitch_rate=0.
   if self.previous_flow is not None and speed>=1.:
    prior_time,prior=self.previous_flow;elapsed=body.seconds-prior_time;old_speed=math.hypot(*prior)
    if old_speed>=1. and 0<elapsed<=.02000001:
     a=[x/old_speed for x in prior];b=[x/speed for x in flow];axis=cross(a,b);length=math.hypot(*axis);angle=math.atan2(length,max(-1.,min(1.,sum(x*y for x,y in zip(a,b)))))
     if length>1e-15:
      omega=[x*angle/(length*elapsed) for x in axis];q=body.rigid.attitude;self.flow_pitch_rate=rotate([q[0],-q[1],-q[2],-q[3]],omega)[1]
   self.previous_flow=(body.seconds,flow[:])
  start=body.seconds;end=start+dt;due=release_seconds+self.config['delay_s'] if self.automatic else self.trigger_at
  if self.power.seconds>start+1e-9:raise ValueError('Canard clock ahead of released body')
  self.power.advance(max(start,self.power.seconds))
  if not self.commanded and due is not None and due<=end:
   self.power.advance(max(start,due,self.power.seconds))
   for k in (1,2):self.power.command(k,self.power.seconds)
   self.commanded=True
  self.power.advance(end)
  fired=[x['fired_at'] for x in self.power.channels.values() if x['fired_at'] is not None]
  if fired and self.deployed_at is None:
   self.deployed_at=min(fired);self.events.append(dict(seconds=self.deployed_at,event='canards_deployed'))
  fraction=0. if self.deployed_at is None else max(0.,min(1.,(end-max(start,self.deployed_at))/dt))
  force=[0.,0.,0.];torque=[0.,0.,0.]
  if fraction:
   attitude=body.rigid.attitude;inverse=[attitude[0]]+[-x for x in attitude[1:]]
   for s in self.config['surfaces']:
    arm=s['lever_body_m'];position=[x+y for x,y in zip(body.position,rotate(attitude,arm))];velocity=[x+y for x,y in zip(body.velocity,rotate(attitude,cross(body.rigid.rate,arm)))]
    rho,relative=atmosphere.air_state(position,velocity);local=rotate(inverse,relative);normal=s['normal_body'];speed=sum(x*y for x,y in zip(local,normal))
    # Both estimated laws oppose the local normal velocity and remove energy.
    # The optional linear law uses total local airspeed; crossflow remains
    # the exact existing default. Neither is recovered Apollo aerodynamic data.
    factor=math.hypot(*local) if s.get('normal_force_model','crossflow')=='linear_normal_flow' else abs(speed)
    f=[-fraction*.5*rho*s['drag_area_m2']*factor*speed*x for x in normal];t=cross(arm,f)
    force=[x+y for x,y in zip(force,f)];torque=[x+y for x,y in zip(torque,t)]
  if fraction and 'pitch_table' in self.config:
   table=self.config['pitch_table'];arm=table['balance_arm_body_m'];attitude=body.rigid.attitude;inverse=[attitude[0]]+[-x for x in attitude[1:]]
   # Static tunnel coefficients use freestream, not velocity at an arbitrary
   # balance reference. Rotation is represented by the explicit derivatives.
   rho,relative=atmosphere.air_state(body.position,body.velocity);local=rotate(inverse,relative);alpha=math.degrees(math.atan2(local[2],local[0]));q=.5*rho*sum(x*x for x in local)
   rows=table['rows']
   for left,right in zip(rows,rows[1:]):
    if left[0]<=alpha<=right[0]:
     f=(alpha-left[0])/(right[0]-left[0]);cn,ca,cm=[x+f*(y-x) for x,y in zip(left[1:],right[1:])];break
   load=fraction*2*q*table['reference_area_m2'];force_table=[-load*ca,0.,-load*cn];moment=cross(arm,force_table);moment[1]+=load*table['reference_diameter_m']*cm
   # Declared modal closure uses the estimated heat-shield-forward table slope.
   slope=(rows[-2][1]-rows[-1][1])/math.radians(rows[-1][0]-rows[-2][0]);moment_slope=(rows[-2][3]-rows[-1][3])/math.radians(rows[-1][0]-rows[-2][0]);K=2*q*table['reference_area_m2']*abs(arm[0]*slope+table['reference_diameter_m']*moment_slope)
   K+=max(0.,getattr(self,'combined_body_pitch_stiffness',0.))
   D=2*table['damping_ratio']*math.sqrt(body.rigid.inertia[1][1]*K) if self.attachment=='CM_ESCAPE' else 0.
   moment[1]-=fraction*D*(body.rigid.rate[1]-table.get('unsteady_pitch_fraction',0.)*self.flow_pitch_rate)
   force=[x+y for x,y in zip(force,force_table)];torque=[x+y for x,y in zip(torque,moment)]
   self.table_last=dict(flow_pitch_rate_rad_s=self.flow_pitch_rate,unsteady_pitch_fraction=table.get('unsteady_pitch_fraction',0.),seconds=start,alpha_deg=alpha,coefficients=[cn,ca,cm],dynamic_pressure_pa=q,force_body_n=force_table,moment_body_nm=moment,estimated_tail=not -100<=alpha<=100,low_mach_extrapolation=True,flight_calibrated=False)
  if fraction and self.attachment=='CM_ESCAPE' and self.config.get('whole_vehicle_damping') is not None:
   # Explicit modal engineering closure for unmodeled whole-vehicle/wake
   # damping. K is the near-axial canard stiffness estimate q*A*lever.
   # This is NOT a measured Apollo derivative; spin damping remains the
   # resolved local-velocity panel model. Each added term removes energy.
   rho,relative=atmosphere.air_state(body.position,body.velocity);q=.5*rho*sum(x*x for x in relative)
   stiffness=[0.,sum(q*s['drag_area_m2']*abs(s['lever_body_m'][0])*s['normal_body'][2]**2 for s in self.config['surfaces']),sum(q*s['drag_area_m2']*abs(s['lever_body_m'][0])*s['normal_body'][1]**2 for s in self.config['surfaces'])]
   coeff=[2*self.config['whole_vehicle_damping']['ratio']*math.sqrt(body.rigid.inertia[i][i]*stiffness[i]) for i in range(3)]
   damping_torque=[-fraction*k*w for k,w in zip(coeff,body.rigid.rate)]
   torque=[x+y for x,y in zip(torque,damping_torque)]
   self.damping_last=dict(seconds=start,dynamic_pressure_pa=q,stiffness_nm_rad=stiffness,coefficient_nm_s_rad=coeff,rate_rad_s=body.rigid.rate[:],torque_body_nm=damping_torque,power_w=sum(x*y for x,y in zip(damping_torque,body.rigid.rate)))
  self.force=force;self.torque=torque;return force,torque
 def snapshot(self):return dict(**({'pitch_table_last':copy.deepcopy(getattr(self,'table_last',None))} if 'pitch_table' in self.config else {}),**({'whole_vehicle_damping':copy.deepcopy(self.damping_last)} if self.config.get('whole_vehicle_damping') is not None else {}),**({} if self.automatic else dict(command_owner='automatic_abort',pending_command_s=self.trigger_at)),configuration=copy.deepcopy(self.config),attachment=self.attachment,power=self.power.snapshot(),deployed_at=self.deployed_at,commanded=self.commanded,force_body_n=self.force[:],torque_body_nm=self.torque[:],events=copy.deepcopy(self.events),flight_calibrated=False,turnaround_qualified=False)

