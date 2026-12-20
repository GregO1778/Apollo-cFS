"""Explicit fixed-COM propellant mass properties; no inferred flight calibration."""
import math
from rigid_body import physical_inertia,tensor,parallel_axis
from reference_frames import vector

class MassProperties:
 def __init__(self,config,stage,retained_dry_mass=None):
  keys={'retained_dry_inertia_kg_m2','main_fuel_inertia_per_kg_m2','rcs_fuel_inertia_per_kg_m2','provenance'}
  if stage:keys|={'stage_dry_inertia_kg_m2','stage_fuel_inertia_per_kg_m2'}
  if not isinstance(config,dict) or set(config)-{'geometry'}!=keys:raise ValueError('Explicit component mass properties and provenance required')
  if not isinstance(config['provenance'],str) or not config['provenance'].strip():raise ValueError('Mass property provenance required')
  if stage and not config.get('geometry') and (not stage.rigid_separation or any(stage.rigid_separation['com_separation_body_m'])):raise ValueError('Variable mass profile currently requires coincident component COMs')
  self.values={k:physical_inertia(v,allow_zero='per_kg' in k) for k,v in config.items() if k not in ('provenance','geometry')}
  for k,v in self.values.items():
   if 'dry_inertia' in k:tensor(v)
  self.geometry=None
  if 'geometry' in config:
   names={'retained_dry','main_fuel','rcs_fuel'}|({'stage_dry','stage_fuel'} if stage else set())
   geometry=config['geometry']
   if not isinstance(geometry,dict) or set(geometry)!={n+'_center_body_m' for n in names}:raise ValueError('Complete structural-datum mass centers required')
   if type(retained_dry_mass) not in (int,float) or not math.isfinite(retained_dry_mass) or retained_dry_mass<=0:raise ValueError('Positive retained dry mass required')
   self.geometry={n:vector(geometry[n+'_center_body_m'],3,'Mass center') for n in names}
   if any(math.hypot(*v)>20 for v in self.geometry.values()):raise ValueError('Mass center outside 20 m structural-datum envelope')
   self.dry_mass=retained_dry_mass
   self.stage_dry_mass=stage.config['dry_mass_kg'] if stage else 0.
 def _group(self,items):
  # Inertias are about the individual material centers, all in shared body axes.
  mass=sum(m for m,_,_ in items)
  center=[sum(m*c[i] for m,c,_ in items)/mass for i in range(3)]
  inertia=[[0.]*3 for _ in range(3)]
  for m,c,t in items:
   shift=parallel_axis(m,[c[i]-center[i] for i in range(3)])
   for i in range(3):
    for j in range(3):inertia[i][j]+=t[i][j]+shift[i][j]
  return dict(mass_kg=mass,center_body_m=center,inertia_kg_m2=tensor(inertia)[0])
 def state(self,fuel,rcs_fuel,stage_fuel,attached):
  if self.geometry is None:raise ValueError('Explicit moving-center geometry required')
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (fuel,rcs_fuel,stage_fuel)):raise ValueError('Nonnegative finite propellant masses required')
  if type(attached) is not bool:raise ValueError('Explicit attachment state required')
  g=self.geometry;v=self.values
  def fuel_item(name,mass):return (mass,g[name],[[mass*x for x in row] for row in v[name+'_inertia_per_kg_m2']])
  retained=self._group([(self.dry_mass,g['retained_dry'],v['retained_dry_inertia_kg_m2']),fuel_item('main_fuel',fuel),fuel_item('rcs_fuel',rcs_fuel)])
  released=self._group([(self.stage_dry_mass,g['stage_dry'],v['stage_dry_inertia_kg_m2']),fuel_item('stage_fuel',stage_fuel)]) if 'stage_dry' in g else None
  if attached and released is None:raise ValueError('Attached mass requires stage geometry')
  assembly=self._group([(b['mass_kg'],b['center_body_m'],b['inertia_kg_m2']) for b in ([retained,released] if attached else [retained])])
  return dict(**assembly,retained=retained,released=released,attached=attached)
 def components(self,fuel,rcs_fuel,stage_fuel):
  if any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (fuel,rcs_fuel,stage_fuel)):raise ValueError('Nonnegative finite propellant masses required')
  if self.geometry is not None:
   state=self.state(fuel,rcs_fuel,stage_fuel,False)
   return state['retained']['inertia_kg_m2'],state['released']['inertia_kg_m2'] if state['released'] else [[0.]*3 for _ in range(3)]
  v=self.values
  retained=[[v['retained_dry_inertia_kg_m2'][i][j]+fuel*v['main_fuel_inertia_per_kg_m2'][i][j]+rcs_fuel*v['rcs_fuel_inertia_per_kg_m2'][i][j] for j in range(3)] for i in range(3)]
  stage=[[v['stage_dry_inertia_kg_m2'][i][j]+stage_fuel*v['stage_fuel_inertia_per_kg_m2'][i][j] for j in range(3)] for i in range(3)] if 'stage_dry_inertia_kg_m2' in v else [[0.]*3 for _ in range(3)]
  return retained,stage
 def assembly(self,fuel,rcs_fuel,stage_fuel,attached):
  if self.geometry is not None:return self.state(fuel,rcs_fuel,stage_fuel,attached)['inertia_kg_m2']
  a,b=self.components(fuel,rcs_fuel,stage_fuel)
  return tensor([[a[i][j]+(b[i][j] if attached else 0) for j in range(3)] for i in range(3)])[0]
