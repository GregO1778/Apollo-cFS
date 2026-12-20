import unittest
from sivb_point_level import SivbPointLevel
from saturn_propulsion import SaturnPropulsion,bench_configuration

def config():return dict(fuel_kg=1.,oxidizer_kg=None,delay_s=.025,powered=True,failed_arm=False,stuck=dict(fuel='healthy',oxidizer='healthy'),provenance='Synthetic point-level threshold/cutoff delay; source006 ARM')
class PointLevelTests(unittest.TestCase):
 def test_arm_and_continuous_delay_required(self):
  p=SivbPointLevel(config());p.advance(.02,.5,5.,True);self.assertFalse(p.tripped)
  p.command(0o6,.02);p.advance(.04,.5,5.,True);self.assertAlmostEqual(p.due,.065)
  p.advance(.06,2.,5.,True);self.assertIsNone(p.due)
  p.advance(.08,.5,5.,True);p.advance(.10,.5,5.,True);self.assertFalse(p.tripped)
  p.advance(.105,.5,5.,True);self.assertTrue(p.tripped)
  p.config['powered']=False;p.advance(.12,2.,5.,False);self.assertTrue(p.tripped)
 def test_failed_arm_wet_dry_and_supply_loss(self):
  for field,value in [('failed_arm',True),('powered',False),('stuck',dict(fuel='wet',oxidizer='healthy'))]:
   c=config();c[field]=value;p=SivbPointLevel(c);p.command(0o6,0)
   for i in range(4):p.advance((i+1)*.02,.5,5.,True)
   self.assertFalse(p.tripped)
  c=config();c['stuck']['fuel']='dry';p=SivbPointLevel(c);p.command(0o6,0)
  for i in range(4):p.advance((i+1)*.02,50.,5.,True)
  self.assertTrue(p.tripped)
 def test_actual_plant_cutoff_at_internal_deadline_and_mass_conserved(self):
  c=bench_configuration();s=c['stages']['SIVB'];s['point_level']=config();p=SaturnPropulsion(c)
  s=p.stages['SIVB'];s['fuel']=.5;s['commands']=[True];s['starts']=1;s['cutoff_enabled']=True;p.initial_mass=p.mass
  p.consume(dict(sequence=1,cycle=0,stage_mask=0o10000000,address=0o6))
  for i in range(4):p.advance((i+1)*.02)
  s=p.stages['SIVB'];self.assertTrue(s['point_level'].tripped);self.assertFalse(s['commands'][0])
  event=next(e for e in p.events if e['kind']=='point_level_cutoff');self.assertAlmostEqual(event['seconds'],.045)
  self.assertAlmostEqual(p.mass+p.released_mass+p.external_consumed_mass+sum(x['burned'] for x in p.stages.values()),p.initial_mass,places=8)
  with self.assertRaisesRegex(ValueError,'point-level'):p._start('SIVB')
 def test_bad_time_is_atomic_and_unpowered_arm_not_replayed(self):
  c=config();c['powered']=False;p=SivbPointLevel(c);p.command(0o6,0);p.config['powered']=True;self.assertFalse(p.armed)
  before=p.snapshot()
  for t in (True,-1,.03,float('nan')):
   with self.assertRaises(ValueError):p.advance(t,1.,5.,True)
   self.assertEqual(p.snapshot(),before)
if __name__=='__main__':unittest.main()
