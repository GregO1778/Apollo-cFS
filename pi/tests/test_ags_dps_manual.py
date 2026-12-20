import copy,itertools,unittest
from descent_engine import DescentEngine
from lunar_environment import LunarEnvironment
from test_descent_engine import configuration,state as throttle_state
from test_propulsion_separation import fixture,state
class AgsDpsManualTests(unittest.TestCase):
 def model(self,fuel=2):
  c=fixture(fuel);c['main_engine_control']='selected';c['descent_engine'].update(manual_throttle_fraction=.5,response_s=0);return LunarEnvironment(c)
 def test_128_source_arm_and_conflict_combinations(self):
  count=0
  for armed,disarmed,ags,ao,af,po,pf in itertools.product((False,True),repeat=7):
   m=self.model();m.armed=armed;s=state();s['channel30']=0o20|(0o1000 if ags else 0)|(4 if disarmed else 0);s['channel11']=(0o10000 if po else 0)|(0o20000 if pf else 0)
   word=0o777777&(~0o2000 if ao else 0o777777)&(~0o1000 if af else 0o777777)
   m.step(.02,word,s);on,off=(ao,af) if ags else (po,pf);enabled=armed and not disarmed and on and not off
   self.assertEqual(m.descent_engine.force,20000 if enabled else 0);self.assertEqual(m.fuel,10);self.assertEqual(m.stage.fuel<2,enabled);count+=1
  self.assertEqual(count,128)
 def test_manual_fraction_does_not_reset_or_replace_pgns_accumulator(self):
  c=configuration(manual_throttle_fraction=.5);c['response_s']=0;e=DescentEngine(c);s=throttle_state();s['channel30']=0o20
  e.step(.02,s,True,2);s['throttle']['positive']=100;e.step(.02,s,True,2)
  self.assertEqual(e.force,20000);self.assertAlmostEqual(e.command,.3);s['channel30']=0;e.step(.02,s,True,2)
  self.assertAlmostEqual(e.force,12000);self.assertFalse(e.snapshot()['manual_throttle_active'])
 def test_ags_auto_throttle_and_missing_configuration_rejected(self):
  m=self.model();s=state();s['channel30']=0o1000;before=copy.deepcopy(m.snapshot())
  with self.assertRaisesRegex(ValueError,'manual throttle'):m.step(.02,0o775777,s)
  self.assertEqual(m.snapshot(),before)
  c=fixture();c['main_engine_control']='selected'
  with self.assertRaises(ValueError):LunarEnvironment(c)
 def test_stage_exhaustion_cannot_draw_retained_fuel(self):
  m=self.model(1e-6);s=state();s['channel30']=0o1020;m.step(.02,0o775777,s)
  self.assertEqual(m.stage.fuel,0);self.assertEqual(m.fuel,10);m.step(.02,0o775777,s);self.assertEqual(m.descent_engine.force,0)
 def test_shutdown_tail_blocks_staging(self):
  m=self.model();m.descent_engine.config['shutdown_delay_s']=.03;s=state();s['channel30']=0o1020;m.step(.02,0o775777,s);s['channel30']|=4;m.step(.02,0o775777,s)
  with self.assertRaisesRegex(ValueError,'finish shutdown'):m.separate()
  m.step(.02,0o775777,s);m.step(.02,0o775777,s);self.assertEqual(m.descent_engine.force,0);m.separate();self.assertEqual(len(m.stage_events),1)
 def test_invalid_manual_settings(self):
  for x in (True,-.1,.05,1.1,float('nan')):
   with self.assertRaises(ValueError):DescentEngine(configuration(manual_throttle_fraction=x))
if __name__=='__main__':unittest.main()
