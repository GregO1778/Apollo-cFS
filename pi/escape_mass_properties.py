"""Finite rigid propellant inventories in the initial escaped-assembly frame.

Grain centroids and specific tensors are explicit estimates. Fixed structure
is recovered from the supplied initial assembly; it is never depleted with fuel.
"""
import copy,math
from reference_frames import vector,rotate
from rigid_body import physical_inertia,parallel_axis,tensor,cross

class EscapeMassProperties:
 def __init__(self,c):
  if not isinstance(c,dict) or set(c)!={'grains','provenance'} or not isinstance(c['provenance'],str) or not c['provenance'].strip():raise ValueError('Explicit mass-property provenance required')
  if not isinstance(c['grains'],dict) or set(c['grains'])!={'main','pitch'}:raise ValueError('Main and pitch grain definitions required')
  for grain in c['grains'].values():
   if not isinstance(grain,dict) or set(grain)!={'initial_mass_kg','center_body_m','inertia_per_kg_m2'}:raise ValueError('Complete grain mass and geometry required')
   m=grain['initial_mass_kg']
   if type(m) not in (int,float) or not math.isfinite(m) or m<0:raise ValueError('Finite nonnegative grain mass required')
   if math.hypot(*vector(grain['center_body_m'],3,'Grain centre'))>20:raise ValueError('Bounded grain installation required')
   physical_inertia(grain['inertia_per_kg_m2'],allow_zero=True)
  self.config=copy.deepcopy(c);self.reference=None;self.current=None
 def initialize(self,mass,inertia):
  if self.reference is not None:raise ValueError('Mass-property frame already initialized')
  if type(mass) not in (int,float) or not math.isfinite(mass) or mass<=0:raise ValueError('Positive initial assembly mass required')
  physical_inertia(inertia);grains=self.config['grains'];dry=mass-sum(g['initial_mass_kg'] for g in grains.values())
  if dry<=0:raise ValueError('Positive retained structure mass required')
  center=[-sum(g['initial_mass_kg']*g['center_body_m'][i] for g in grains.values())/dry for i in range(3)]
  shift=parallel_axis(dry,center);fixed=[[inertia[i][j]-shift[i][j] for j in range(3)] for i in range(3)]
  for g in grains.values():
   shift=parallel_axis(g['initial_mass_kg'],g['center_body_m'])
   for i in range(3):
    for j in range(3):fixed[i][j]-=g['initial_mass_kg']*g['inertia_per_kg_m2'][i][j]+shift[i][j]
  physical_inertia(fixed);tensor(fixed)
  self.reference=dict(mass_kg=mass,inertia_kg_m2=copy.deepcopy(inertia),dry_mass_kg=dry,dry_center_body_m=center,dry_inertia_kg_m2=fixed)
  self.current=self.properties({k:g['initial_mass_kg'] for k,g in grains.items()})
 def properties(self,remaining):
  if self.reference is None:raise ValueError('Initial assembly required')
  if not isinstance(remaining,dict) or set(remaining)!=set(self.config['grains']):raise ValueError('Both remaining grain inventories required')
  for k,m in remaining.items():
   if type(m) not in (int,float) or not math.isfinite(m) or not 0<=m<=self.config['grains'][k]['initial_mass_kg']:raise ValueError('Grain inventory outside initial bounds')
  d=self.reference;mass=d['dry_mass_kg']+sum(remaining.values());center=[(d['dry_mass_kg']*d['dry_center_body_m'][i]+sum(m*self.config['grains'][k]['center_body_m'][i] for k,m in remaining.items()))/mass for i in range(3)]
  shift=parallel_axis(d['dry_mass_kg'],[x-y for x,y in zip(d['dry_center_body_m'],center)])
  inertia=[[d['dry_inertia_kg_m2'][i][j]+shift[i][j] for j in range(3)] for i in range(3)]
  for k,m in remaining.items():
   g=self.config['grains'][k];shift=parallel_axis(m,[x-y for x,y in zip(g['center_body_m'],center)])
   for i in range(3):
    for j in range(3):inertia[i][j]+=m*g['inertia_per_kg_m2'][i][j]+shift[i][j]
  physical_inertia(inertia);tensor(inertia)
  return dict(mass_kg=mass,center_body_m=center,inertia_kg_m2=inertia,remaining_kg=copy.deepcopy(remaining))
 def apply(self,body,remaining):
  new=self.properties(remaining)
  if any(remaining[k]-self.current['remaining_kg'][k]>8*math.ulp(self.config['grains'][k]['initial_mass_kg']) for k in remaining):raise ValueError('Propellant cannot be replenished')
  remaining={k:min(m,self.current['remaining_kg'][k]) for k,m in remaining.items()};new=self.properties(remaining)
  delta=[x-y for x,y in zip(new['center_body_m'],self.current['center_body_m'])]
  body.position=[x+y for x,y in zip(body.position,rotate(body.rigid.attitude,delta))]
  body.velocity=[x+y for x,y in zip(body.velocity,rotate(body.rigid.attitude,cross(body.rigid.rate,delta)))]
  body.mass=new['mass_kg'];body.rigid.inertia,body.rigid.factor=tensor(new['inertia_kg_m2']);self.current=new
  return delta
 def snapshot(self):return dict(configuration=copy.deepcopy(self.config),reference=copy.deepcopy(self.reference),current=copy.deepcopy(self.current),flight_calibrated=False,assumptions=['Fixed grain centroids and specific inertia','Rigid co-rotating outflow; no slosh or jet damping'])

