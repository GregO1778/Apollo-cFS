import unittest
from lm_nominal_mass import NominalLmMass
from lm_control_data import MASS_POINTS,RCS_FUEL_KG
from rigid_body import physical_inertia
class NominalMassTests(unittest.TestCase):
 def model(self,stage):return NominalLmMass(dict(source_dataset='mit-lm-1968',vehicle_stage=stage),None,MASS_POINTS[stage][0][1]-RCS_FUEL_KG)
 def test_matches_every_published_main_propellant_point(self):
  for stage in MASS_POINTS:
   m=self.model(stage)
   for f,mass,center,inertia in MASS_POINTS[stage]:
    p=m.state(m.capacity*f,266.7,0,False)
    self.assertAlmostEqual(p['mass_kg'],mass)
    for a,b in zip(p['center_body_m'],center):self.assertAlmostEqual(a,b)
    for a,b in zip(sum(p['inertia_kg_m2'],[]),sum(inertia,[])):self.assertAlmostEqual(a,b,places=8)
 def test_mass_and_realizable_inertia_over_depletion_envelope(self):
  for stage in MASS_POINTS:
   m=self.model(stage)
   for i in range(21):
    for j in range(11):
     fuel=m.capacity*i/20;rcs=266.7*j/10;p=m.state(fuel,rcs,0,False)
     self.assertAlmostEqual(p['mass_kg'],m.dry+fuel+rcs,places=7)
     physical_inertia(p['inertia_kg_m2'])
     self.assertFalse(p['apollo17_calibrated'])
 def test_nominal_mass_curve_is_used_by_powered_vehicle(self):
  from lunar_environment import LunarEnvironment
  from lm_control_data import mass_properties,rcs_configuration,NAVIGATION_BASE_M
  p=mass_properties('descent',1);com=p['com_station_m']
  config=dict(dry_mass_kg=6780.8,fuel_kg=7977.8,armed=True,main_engine_control='pgns',main_engine_direction_body=[1,0,0],
   mass_properties=dict(source_dataset='mit-lm-1968',vehicle_stage='descent'),
   descent_engine=dict(max_thrust_n=43203.3,isp_s=303,fraction_per_pulse=.001,initial_fraction=1,minimum_fraction=.1,response_s=0,provenance='Nominal integration check'),
   rigid_body=dict(inertia_kg_m2=p['inertia_kg_m2'],external_body_torque_nm=[0,0,0],thrust_lever_body_m=[3.9116-com[0],-com[1],-com[2]],provenance='Nominal integration check'),
   instrument_locations=dict(pipa_body_m=[a-b for a,b in zip(NAVIGATION_BASE_M,com)],asa_body_m=[0,0,0],provenance='Nominal PIPA, test ASA mount'),
   radar=dict(landing_aperture_body_m=[0,0,0],rendezvous_aperture_body_m=[0,0,0]),rcs=rcs_configuration(com))
  m=LunarEnvironment(config)
  state=dict(channel32=0o77777,channel5=0,channel6=0,channel30=0,channel11=0o10000,throttle=dict(positive=0,negative=0,zero=0))
  for _ in range(50):m.step(.02,0o777777,state)
  self.assertAlmostEqual(m.fuel,7977.8-43203.3/(303*9.80665),places=8)
  self.assertNotEqual(m.rigid.inertia,p['inertia_kg_m2'])
  self.assertEqual(m.rigid.inertia,m.mass_geometry['inertia_kg_m2'])
  self.assertAlmostEqual(m.mass_geometry['mass_kg'],m.dry+m.fuel+m.rcs.fuel)
  self.assertGreater(m.pipa[0].total,0)
 def test_limits_and_unimplemented_separation_fail_closed(self):
  m=self.model('descent')
  for args in ((-1,266.7,0,False),(m.capacity+1,266.7,0,False),(0,267,0,False),(0,0,1,False),(0,0,0,True)):
   with self.assertRaises(ValueError):m.state(*args)
  with self.assertRaises(ValueError):NominalLmMass(dict(source_dataset='mit-lm-1968',vehicle_stage='descent'),object(),6780.8)
if __name__=='__main__':unittest.main()
