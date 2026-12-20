import copy
import math
import unittest
from moving_mass_acceptance import configuration
from lunar_environment import LunarEnvironment
from mass_properties import MassProperties
from rigid_body import cross,mv
from reference_frames import rotate
from test_propulsion_separation import state

def diagonal(v):return [[v if i==j else 0. for j in range(3)] for i in range(3)]

class MovingMassTests(unittest.TestCase):
 def assertVector(self,a,b,places=9):
  for x,y in zip(a,b):self.assertAlmostEqual(x,y,places=places)
 def test_two_center_geometry_independent_parallel_axis(self):
  cfg=dict(retained_dry_inertia_kg_m2=diagonal(10),main_fuel_inertia_per_kg_m2=diagonal(2),rcs_fuel_inertia_per_kg_m2=diagonal(0),provenance='analytic two-component case',geometry=dict(retained_dry_center_body_m=[0,0,0],main_fuel_center_body_m=[2,0,0],rcs_fuel_center_body_m=[0,0,0]))
  m=MassProperties(cfg,None,100)
  for fuel in (100,50,1,0):
   s=m.state(fuel,0,0,False);center=2*fuel/(100+fuel)
   self.assertVector(s['center_body_m'],[center,0,0])
   expected=10+2*fuel+4*100*fuel/(100+fuel)
   self.assertAlmostEqual(s['inertia_kg_m2'][0][0],10+2*fuel)
   self.assertAlmostEqual(s['inertia_kg_m2'][1][1],expected)
   self.assertAlmostEqual(s['inertia_kg_m2'][2][2],expected)
 def test_removal_preserves_all_retained_mount_world_positions_and_velocities(self):
  e=LunarEnvironment(configuration());before=copy.deepcopy(e)
  end=e.mass_properties.state(5,0,0,True)
  e._move_mass_center(end)
  for name in ('pipa','asa'):
   self.assertVector([a+b for a,b in zip(before.position,rotate(before.attitude,before.instrument_offsets[name]))],[a+b for a,b in zip(e.position,rotate(e.attitude,e.instrument_offsets[name]))],places=8)
   self.assertVector([a+b for a,b in zip(before.velocity,rotate(before.attitude,cross(before.rate,before.instrument_offsets[name])))],[a+b for a,b in zip(e.velocity,rotate(e.attitude,cross(e.rate,e.instrument_offsets[name])))])
  for old,new in ((before.thrust_lever,e.thrust_lever),(before.radar.landing_aperture,e.radar.landing_aperture),(before.radar.rendezvous_aperture,e.radar.rendezvous_aperture)):
   self.assertVector([a+b for a,b in zip(before.position,rotate(before.attitude,old))],[a+b for a,b in zip(e.position,rotate(e.attitude,new))],places=8)
  self.assertEqual(e.pending_pipa_dv,[0,0,0]);self.assertEqual(e.pending_asa_dv,[0,0,0])
 def test_removal_linear_and_angular_momentum_account_for_discarded_material(self):
  e=LunarEnvironment(configuration());e.velocity=[5,-3,2]
  initial=copy.deepcopy(e.mass_geometry);v=e.velocity[:];w=e.rate[:]
  loss=4.;q=e.attitude[:];oldcenter=initial['center_body_m']
  arm=[a-b for a,b in zip(e.mass_properties.geometry['main_fuel'],oldcenter)]
  removed_v=[a+b for a,b in zip(v,rotate(q,cross(w,arm)))]
  e._move_mass_center(e.mass_properties.state(10-loss,0,0,True))
  final=e.mass_geometry;m=initial['mass_kg'];n=final['mass_kg']
  self.assertVector([m*x for x in v],[n*a+loss*b for a,b in zip(e.velocity,removed_v)])
  # All angular momentum is about the SAME old centroid in its comoving frame.
  offset=[a-b for a,b in zip(final['center_body_m'],oldcenter)]
  old=mv(initial['inertia_kg_m2'],w)
  keep=mv(final['inertia_kg_m2'],w)
  keep_orbit=cross(offset,[n*x for x in cross(w,offset)])
  removed_spin=mv([[loss*x for x in row] for row in e.mass_properties.values['main_fuel_inertia_per_kg_m2']],w)
  removed_orbit=cross(arm,[loss*x for x in cross(w,arm)])
  self.assertVector(old,[sum(x) for x in zip(keep,keep_orbit,removed_spin,removed_orbit)])
 def test_stage_release_uses_depleted_component_geometry_and_keeps_sensor_continuous(self):
  e=LunarEnvironment(configuration())
  # Remove fuel before separation without changing any retained physical point.
  e._move_mass_center(e.mass_properties.state(4,0,0,True));e.fuel=4
  before=copy.deepcopy(e)
  e.separate();r=e.stage_events[-1]['rigid_separation']
  self.assertVector(r['linear_momentum_before'],r['linear_momentum_after'])
  self.assertVector(r['angular_momentum_about_original_com_before'],r['angular_momentum_about_original_com_after'])
  self.assertVector([a+b for a,b in zip(before.position,rotate(before.attitude,before.instrument_offsets['pipa']))],[a+b for a,b in zip(e.position,rotate(e.attitude,e.instrument_offsets['pipa']))],places=8)
  self.assertEqual(e.rigid.inertia,e.mass_geometry['inertia_kg_m2'])
  self.assertFalse(e.mass_geometry['attached']);self.assertFalse(e.radar.landing_available)
 def test_geometry_and_mount_validation(self):
  for change in ('mount','radar','center','stage','inertia'):
   c=configuration()
   if change=='mount':c.pop('instrument_locations')
   if change=='radar':c['radar'].pop('landing_aperture_body_m')
   if change=='center':c['mass_properties']['geometry']['main_fuel_center_body_m']=[math.nan,0,0]
   if change=='stage':c['attached_stage']['rigid_separation']['com_separation_body_m']=[0,0,0]
   if change=='inertia':c['attached_stage']['rigid_separation']['retained_inertia_kg_m2']=diagonal(1)
   with self.assertRaises(ValueError):LunarEnvironment(c)
 def test_powered_ascent_geometry_changes_and_replay_is_exact(self):
  e=LunarEnvironment(configuration());e.separate();e.step(.02,0o777777,state(False));clone=copy.deepcopy(e)
  old=e.mass_geometry['center_body_m'][:]
  for _ in range(50):
   self.assertEqual(e.step(.02,0o777777,state(True)),clone.step(.02,0o777777,state(True)))
  self.assertEqual(e.snapshot(),clone.snapshot());self.assertLess(e.fuel,10)
  self.assertNotEqual(e.mass_geometry['center_body_m'],old)
  self.assertEqual(e.rigid.inertia,e.mass_geometry['inertia_kg_m2'])
 def test_simultaneous_descent_rcs_burn_preserves_mass_and_mount_geometry(self):
  from test_rcs_actuators import config as rcs_config
  from test_landing_gear import gear
  from staging import AttachedStage
  c=configuration();c['rcs']=rcs_config();c['landing_gear']=gear('attached_stage')
  c['attached_stage']['fuel_kg']=2
  mp=MassProperties(c['mass_properties'],AttachedStage(c['attached_stage']),c['dry_mass_kg'])
  props=mp.state(c['fuel_kg'],10,2,True);c['rigid_body']['inertia_kg_m2']=props['inertia_kg_m2']
  r=c['attached_stage']['rigid_separation']
  for name in ('retained','released'):r[name+'_inertia_kg_m2']=props[name]['inertia_kg_m2']
  r['com_separation_body_m']=[a-b for a,b in zip(props['released']['center_body_m'],props['retained']['center_body_m'])]
  e=LunarEnvironment(c);old=copy.deepcopy(e);initial=props['center_body_m']
  for _ in range(10):e.step(.02,0o777777,{**state(True),'channel5':1,'channel6':0})
  self.assertLess(e.stage.fuel,2);self.assertLess(e.rcs.fuel,10);self.assertEqual(e.fuel,10)
  self.assertAlmostEqual(e.mass_geometry['mass_kg'],e.dry+e.fuel+e.stage.mass+e.rcs.fuel)
  shift=[a-b for a,b in zip(e.mass_geometry['center_body_m'],initial)]
  self.assertVector(e.rcs.jets[0]['location_body_m'],[a-b for a,b in zip(old.rcs.jets[0]['location_body_m'],shift)])
  self.assertVector(e.landing_gear.feet[0],[a-b for a,b in zip(old.landing_gear.feet[0],shift)])
  self.assertIsNotNone(e.landing_gear.last)
  self.assertVector(e.rcs.last_torque,cross(e.rcs.jets[0]['location_body_m'],e.rcs.last_force))
 def test_contact_force_record_is_preserved_and_torque_rebased(self):
  from test_landing_gear import gear
  c=configuration();c['landing_gear']=gear();e=LunarEnvironment(c)
  e.landing_gear.last=dict(force_body_n=[0,0,100],torque_body_nm=[1,2,3],contacts=[dict(penetration_m=.01)])
  center=e.mass_geometry['center_body_m'];end=e.mass_properties.state(5,0,0,True)
  delta=[a-b for a,b in zip(end['center_body_m'],center)]
  e._move_mass_center(end)
  self.assertEqual(e.landing_gear.last['contacts'],[dict(penetration_m=.01)])
  self.assertVector(e.landing_gear.last['torque_body_nm'],[a-b for a,b in zip([1,2,3],cross(delta,[0,0,100]))])
 def test_surface_relocation_rejection_is_atomic(self):
  from lunar_environment import RADIUS
  e=LunarEnvironment(configuration());e.position=[0,0,RADIUS+.001];before=copy.deepcopy(e.snapshot())
  end=copy.deepcopy(e.mass_geometry);end['center_body_m'][2]-=1
  with self.assertRaisesRegex(ValueError,'intersects'):e._move_mass_center(end)
  self.assertEqual(e.snapshot(),before)
 def test_symmetric_splitting_converges_for_powered_rotation(self):
  def run(dt):
   e=LunarEnvironment(configuration());e.separate();e.step(.02,0o777777,state(False))
   for _ in range(round(.4/dt)):e.step(dt,0o777777,state(True))
   return e
  a,b,c=[run(t) for t in (.02,.01,.005)]
  coarse=math.dist(a.rate,b.rate);fine=math.dist(b.rate,c.rate)
  self.assertGreater(coarse,0);self.assertLess(fine,coarse/3.)
  self.assertLess(math.dist(a.rate,c.rate),1e-7)

if __name__=='__main__':unittest.main()
